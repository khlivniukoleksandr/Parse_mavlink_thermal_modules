"""Парсинг CSV із сирими кадрами MAVLink 2 (SCALED_PRESSURE) через pymavlink.

CRC перевіряється pymavlink до того, як значення полів стають доступними.
"""

import argparse
import csv
import logging
import sys
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

from pymavlink.dialects.v20 import common as mavlink2
from pymavlink.dialects.v20.common import MAVLink_scaled_pressure_message

MAVLINK2_START_BYTE = 0xFD
HEADER_SIZE = 10  # старт, len, incompat, compat, seq, sysid, compid, msgid (3 байти)
CRC_SIZE = 2
SIGNATURE_SIZE = 13
FLAG_SIGNED = 0x01
SCALED_PRESSURE_ID = 29
CSV_COLUMNS = ["rx_ms", "frame_hex"]

# Значення за замовчуванням для CLI
DEFAULT_THRESHOLD_C = 2.0
DEFAULT_STEP_MS = 500
DEFAULT_END_MS = 80000
DEFAULT_SYSIDS = (11, 22)
MISSING_TEXT = "—"

logger = logging.getLogger(__name__)


class MavParseError(Exception):
    """Базовий виняток модуля."""


class FrameError(MavParseError):
    """Кадр або рядок відхилено; `reason` — код причини."""

    def __init__(self, reason: str, detail: str = "") -> None:
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason


class CsvFormatError(MavParseError):
    """Невірний заголовок CSV або помилка csv-читача."""


class CrcCheckDisabledError(MavParseError):
    """Перевірку CRC у pymavlink вимкнено (MAV_IGNORE_CRC)."""


@dataclass(frozen=True)
class Measurement:
    rx_ms: int
    sysid: int
    seq: int
    time_boot_ms: int
    temperature_cdeg: int

    @property
    def temperature_c(self) -> float:
        """Температура в °C (вхідне значення в сотих градуса)."""
        return self.temperature_cdeg / 100


@dataclass
class ParseStats:
    total_rows: int = 0
    accepted: int = 0
    rejected_by_reason: Counter[str] = field(default_factory=Counter)


@dataclass
class SourceData:
    """Вимірювання одного джерела (sysid) без дублікатів."""

    unique: dict[int, Measurement] = field(default_factory=dict)  # ключ - time_boot_ms
    duplicates: int = 0


def parse_frame(frame: bytes) -> MAVLink_scaled_pressure_message:
    """Розбирає один кадр MAVLink 2 у повідомлення SCALED_PRESSURE.

    decode() завжди перевіряє CRC разом із crc_extra (для msgid 29 це 115),
    окрім випадку MAVLINK_IGNORE_CRC (змінна оточення MAV_IGNORE_CRC з будь-яким
    непорожнім значенням, навіть "0") - тоді кидаємо CrcCheckDisabledError.
    Підпис кадру не перевіряється (ключа немає), враховується лише його довжина.

    Raises:
        FrameError: кадр відхилено (поле `reason`).
        CrcCheckDisabledError: перевірку CRC вимкнено.
    """
    if mavlink2.MAVLINK_IGNORE_CRC:
        raise CrcCheckDisabledError(
            "MAV_IGNORE_CRC встановлено: перевірку CRC вимкнено"
        )
    if len(frame) < HEADER_SIZE + CRC_SIZE or frame[0] != MAVLINK2_START_BYTE:
        raise FrameError("not_mavlink2")
    if frame[2] & ~FLAG_SIGNED:
        raise FrameError("bad_incompat_flags", f"0x{frame[2]:02x}")
    expected_size = HEADER_SIZE + frame[1] + CRC_SIZE
    if frame[2] & FLAG_SIGNED:
        expected_size += SIGNATURE_SIZE
    if len(frame) != expected_size:
        raise FrameError(
            "length_mismatch", f"got {len(frame)}, expected {expected_size}"
        )
    message_id = frame[7] | frame[8] << 8 | frame[9] << 16
    if message_id != SCALED_PRESSURE_ID:
        raise FrameError("other_msg", f"msgid={message_id}")

    # Новий декодер на кожен кадр: стан не переноситься між кадрами.
    decoder = mavlink2.MAVLink(None)
    decoder.robust_parsing = False  # захисно; decode() його все одно не враховує
    try:
        message = decoder.decode(bytearray(frame))
    except mavlink2.MAVError as error:
        # Після попередніх перевірок (старт, прапорці, довжина, msgid)
        # залишається лише невірний CRC.
        raise FrameError("crc", str(error)) from error
    if not isinstance(message, MAVLink_scaled_pressure_message):
        raise FrameError("other_msg", message.get_type())
    return message


def parse_row(row: list[str]) -> Measurement:
    """Перетворює рядок CSV [rx_ms, frame_hex] на Measurement.

    Raises:
        FrameError: bad_row, bad_hex або причина відхилення кадру.
        CrcCheckDisabledError: перевірку CRC вимкнено.
    """
    if len(row) != 2:
        raise FrameError("bad_row", f"columns={len(row)}")
    try:
        rx_ms = int(row[0])
    except ValueError as error:
        raise FrameError("bad_row", "rx_ms") from error
    if rx_ms < 0:
        raise FrameError("bad_row", "rx_ms < 0")
    try:
        frame = bytes.fromhex(row[1].strip())
    except ValueError as error:
        raise FrameError("bad_hex") from error

    message = parse_frame(frame)
    header = message.get_header()
    return Measurement(
        rx_ms=rx_ms,
        sysid=header.srcSystem,
        seq=header.seq,
        time_boot_ms=message.time_boot_ms,
        temperature_cdeg=message.temperature,
    )


def read_measurements(path: str | Path) -> tuple[list[Measurement], ParseStats]:
    """Читає CSV; повертає прийняті виміри (в порядку файлу) і статистику.

    Відхилені рядки рахуються і логуються (WARNING).

    Raises:
        OSError: файл не вдалося відкрити/прочитати.
        CsvFormatError: невірний заголовок або помилка csv-читача.
        CrcCheckDisabledError: перевірку CRC вимкнено.
    """
    stats = ParseStats()
    measurements: list[Measurement] = []
    with open(path, newline="", encoding="utf-8-sig") as csv_file:
        reader = csv.reader(csv_file)
        try:
            header = next(reader, None)
            if header is None or [name.strip() for name in header] != CSV_COLUMNS:
                raise CsvFormatError(f"невірний заголовок CSV: {header!r}")
            for row in reader:
                if not row:
                    continue
                stats.total_rows += 1
                try:
                    measurement = parse_row(row)
                except FrameError as error:
                    stats.rejected_by_reason[error.reason] += 1
                    logger.warning("рядок %d: відхилено (%s)", reader.line_num, error)
                    continue
                measurements.append(measurement)
                stats.accepted += 1
        except csv.Error as error:
            raise CsvFormatError(
                f"помилка CSV на рядку {reader.line_num}: {error}"
            ) from error
    return measurements, stats


def log_summary(stats: ParseStats) -> None:
    logger.info(
        "Рядків: %d, прийнято: %d, відхилено: %d",
        stats.total_rows,
        stats.accepted,
        sum(stats.rejected_by_reason.values()),
    )
    for reason, count in sorted(stats.rejected_by_reason.items()):
        logger.info("  %s: %d", reason, count)


def deduplicate(measurements: list[Measurement]) -> dict[int, SourceData]:
    """Групує виміри за sysid і прибирає дублікати за (sysid, time_boot_ms).

    Зберігається перша копія (за порядком у файлі). Джерела відсортовані за sysid,
    виміри всередині джерела - за time_boot_ms.
    """
    sources: dict[int, SourceData] = {}
    for item in measurements:
        source = sources.setdefault(item.sysid, SourceData())
        kept = source.unique.get(item.time_boot_ms)
        if kept is None:
            source.unique[item.time_boot_ms] = item
            continue
        source.duplicates += 1
        if kept.temperature_cdeg != item.temperature_cdeg:
            # Суперечить умові задачі (копії мають бути ідентичними); лишаємо першу.
            logger.warning(
                "SYSID %d, time_boot_ms=%d: дублікат має іншу температуру (%d проти %d), залишено першу",
                item.sysid,
                item.time_boot_ms,
                kept.temperature_cdeg,
                item.temperature_cdeg,
            )
    for source in sources.values():
        source.unique = dict(sorted(source.unique.items()))
    return dict(sorted(sources.items()))


@dataclass(frozen=True)
class TemperatureGrid:
    """Температури двох джерел на спільній сітці часу."""

    times_ms: list[int]
    temperatures_c: dict[
        int, list[float | None]
    ]  # sysid -> значення; None = виміру немає
    off_grid_count: int = 0  # вимірювань не на сітці (проігноровано)


def build_grid(
    sources: dict[int, SourceData], sysids: tuple[int, int], step_ms: int, end_ms: int
) -> TemperatureGrid:
    """Будує сітку 0..end_ms з кроком step_ms для заданих sysid.

    Вимірювання не на сітці (не кратні кроку, від'ємні, > end_ms) не губляться
    мовчки: WARNING і лічильник. Невідомі sysid ігноруються з одним WARNING на джерело.
    """
    times_ms = list(range(0, end_ms + 1, step_ms))
    temperatures_c: dict[int, list[float | None]] = {}
    off_grid_count = 0
    for sysid in sysids:
        values: list[float | None] = [None] * len(times_ms)
        source_off_grid = 0
        for time_boot_ms, item in sources.get(sysid, SourceData()).unique.items():
            if time_boot_ms < 0 or time_boot_ms > end_ms or time_boot_ms % step_ms != 0:
                source_off_grid += 1
                logger.debug(
                    "SYSID %d, time_boot_ms=%d: поза сіткою", sysid, time_boot_ms
                )
                continue
            values[time_boot_ms // step_ms] = item.temperature_c
        # Один WARNING на джерело, щоб при іншому кроці сітки не засмічувати вивід.
        if source_off_grid:
            logger.warning(
                "SYSID %d: %d вимірювань поза сіткою, проігноровано",
                sysid,
                source_off_grid,
            )
        off_grid_count += source_off_grid
        temperatures_c[sysid] = values
    for sysid, source in sources.items():
        if sysid not in sysids:
            logger.warning(
                "SYSID %d: невідоме джерело (очікуються %s), кадрів %d проігноровано",
                sysid,
                sysids,
                len(source.unique) + source.duplicates,
            )
    return TemperatureGrid(times_ms, temperatures_c, off_grid_count)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Розбирає аргументи CLI; некоректні значення дають SystemExit."""
    arg_parser = argparse.ArgumentParser(description="Парсинг CSV з кадрами MAVLink 2")
    arg_parser.add_argument("csv_path", help="шлях до CSV (rx_ms,frame_hex)")
    arg_parser.add_argument(
        "--log-level",
        type=str.upper,
        choices=["DEBUG", "INFO", "WARNING", "ERROR"],
        default="INFO",
        help="рівень логування (за замовчуванням INFO)",
    )
    arg_parser.add_argument(
        "--threshold",
        type=float,
        default=DEFAULT_THRESHOLD_C,
        help="поріг DIFF, °C (за замовчуванням %(default)s)",
    )
    arg_parser.add_argument(
        "--step-ms",
        type=int,
        default=DEFAULT_STEP_MS,
        help="крок сітки, мс (за замовчуванням %(default)s)",
    )
    arg_parser.add_argument(
        "--end-ms",
        type=int,
        default=DEFAULT_END_MS,
        help="кінець сітки, мс (за замовчуванням %(default)s)",
    )
    arg_parser.add_argument(
        "--sysids",
        type=int,
        nargs=2,
        default=list(DEFAULT_SYSIDS),
        metavar=("SYSID_A", "SYSID_B"),
        help="два sysid джерел (за замовчуванням 11 22)",
    )
    args = arg_parser.parse_args(argv)
    if args.threshold < 0:
        arg_parser.error("--threshold має бути >= 0")
    if args.step_ms <= 0:
        arg_parser.error("--step-ms має бути > 0")
    if args.end_ms < 0 or args.end_ms % args.step_ms != 0:
        arg_parser.error("--end-ms має бути >= 0 і кратним --step-ms")
    if args.sysids[0] == args.sysids[1]:
        arg_parser.error("--sysids мають відрізнятися")
    return args


def log_grid(grid: TemperatureGrid) -> None:
    """Логує по рядку на кожну точку сітки."""
    for index, time_ms in enumerate(grid.times_ms):
        columns = []
        for sysid, values in grid.temperatures_c.items():
            value = values[index]
            text = MISSING_TEXT if value is None else f"{value:.2f} °C"
            columns.append(f"SYSID {sysid}: {text}")
        logger.info("t=%.1f s  %s", time_ms / 1000, "  ".join(columns))


def main(argv: list[str] | None = None) -> int:
    """CLI. Коди виходу: 0 - ок, 1 - помилка файлу/формату/CRC, 2 - немає валідних кадрів."""
    args = parse_args(argv)
    # Логування налаштовується лише тут: імпорт модуля не має побічних ефектів.
    logging.basicConfig(
        level=args.log_level,
        format="%(asctime)s %(levelname)s %(message)s",
        stream=sys.stderr,
    )
    # basicConfig нічого не робить, якщо в root уже є обробники (напр. у тестах)
    logging.getLogger().setLevel(args.log_level)

    try:
        measurements, stats = read_measurements(args.csv_path)
    except (MavParseError, OSError) as error:
        logger.error("%s", error)
        logger.debug("деталі помилки", exc_info=True)
        return 1
    sources = deduplicate(measurements)
    for source in sources.values():
        for item in source.unique.values():
            logger.debug(
                "rx_ms=%d sysid=%d seq=%d time_boot_ms=%d temperature=%.2f °C (raw %d)",
                item.rx_ms,
                item.sysid,
                item.seq,
                item.time_boot_ms,
                item.temperature_c,
                item.temperature_cdeg,
            )
    grid = build_grid(sources, tuple(args.sysids), args.step_ms, args.end_ms)
    log_grid(grid)
    log_summary(stats)
    for sysid, source in sources.items():
        logger.info(
            "SYSID %d: унікальних вимірювань %d, дублікатів %d",
            sysid,
            len(source.unique),
            source.duplicates,
        )
    # Поріг поки не використовується: потрібен на кроці GAP/DIFF.
    logger.info(
        "Поріг: %.2f °C, крок: %d мс, точок сітки: %d, поза сіткою: %d",
        args.threshold,
        args.step_ms,
        len(grid.times_ms),
        grid.off_grid_count,
    )
    for sysid, values in grid.temperatures_c.items():
        logger.info("SYSID %d: пропущених точок сітки %d", sysid, values.count(None))
    if stats.accepted == 0:
        logger.error("жодного валідного кадру")
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
