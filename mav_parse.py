"""Парсинг CSV із сирими кадрами MAVLink 2 (SCALED_PRESSURE) через pymavlink.

CRC перевіряється pymavlink до того, як значення полів стають доступними.
"""

import argparse
import csv
import logging
import sys
from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import matplotlib
import matplotlib.pyplot as plt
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
MISSING_TEXT = "—"
DEFAULT_EVENTS_PATH = "out/events.csv"
DEFAULT_PLOT_PATH = "out/plot.png"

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
    """Температури всіх джерел на сітці часу"""

    step_ms: int
    times_ms: list[int]
    temperatures_c: dict[
        int, list[float | None]
    ]  # sysid -> значення; None = виміру немає
    off_grid_count: int = 0  # вимірювань не на сітці (проігноровано)


def build_grid(
    sources: dict[int, SourceData], sysids: Sequence[int], step_ms: int, end_ms: int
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
    return TemperatureGrid(step_ms, times_ms, temperatures_c, off_grid_count)


@dataclass(frozen=True)
class Event:
    kind: str  # GAP / DIFF
    start_ms: int
    end_ms: int  # не включно
    sysid: int | None = None  # для GAP
    max_diff_c: float | None = None  # для DIFF


def group_consecutive(indexes: list[int]) -> list[list[int]]:
    """[1, 2, 3, 7, 8] -> [[1, 2, 3], [7, 8]]"""
    groups: list[list[int]] = []
    for index in indexes:
        if groups and index == groups[-1][-1] + 1:
            groups[-1].append(index)
        else:
            groups.append([index])
    return groups


def find_events(grid: TemperatureGrid, threshold_c: float) -> list[Event]:
    """Шукає GAP і DIFF на сітці."""
    events: list[Event] = []
    for sysid, values in grid.temperatures_c.items():
        missing = [i for i, value in enumerate(values) if value is None]
        for group in group_consecutive(missing):
            events.append(Event(
                "GAP", grid.times_ms[group[0]], grid.times_ms[group[-1]] + grid.step_ms, sysid=sysid,
            ))

    # розкид max-min, для двох джерел це просто |a - b|
    # рахуємо в цілих сотих градуса, бо float псує рівно-поріг
    threshold_cdeg = round(threshold_c * 100)
    diffs_cdeg: dict[int, int] = {}
    for index in range(len(grid.times_ms)):
        present = [v[index] for v in grid.temperatures_c.values()]
        present_values = [v for v in present if v is not None]
        if len(present_values) < 2:
            continue
        spread_cdeg = round((max(present_values) - min(present_values)) * 100)
        if spread_cdeg >= threshold_cdeg:
            diffs_cdeg[index] = spread_cdeg
    for group in group_consecutive(list(diffs_cdeg)):
        events.append(Event(
            "DIFF", grid.times_ms[group[0]], grid.times_ms[group[-1]] + grid.step_ms,
            max_diff_c=max(diffs_cdeg[i] for i in group) / 100,
        ))
    return sorted(events, key=lambda e: (e.start_ms, e.kind, e.sysid or 0))


def format_seconds(time_ms: int) -> str:
    """12000 -> 12.0, 12250 -> 12.250 (секунди для журналу)"""
    return f"{time_ms / 1000:.1f}" if time_ms % 100 == 0 else f"{time_ms / 1000:.3f}"


def write_events_csv(events: list[Event], path: str | Path) -> None:
    """Пише журнал подій у CSV"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file, lineterminator="\n")
        writer.writerow(["event", "start_s", "end_s", "sysid", "max_abs_diff_c"])
        for event in events:
            writer.writerow([
                event.kind,
                format_seconds(event.start_ms),
                format_seconds(event.end_ms),
                "" if event.sysid is None else event.sysid,
                "" if event.max_diff_c is None else f"{event.max_diff_c:.2f}",
            ])


def log_event(event: Event) -> None:
    period = f"{format_seconds(event.start_ms)}–{format_seconds(event.end_ms)} s"
    if event.kind == "GAP":
        logger.info("GAP  %s  SYSID %d", period, event.sysid)
    else:
        logger.info("DIFF %s  max %.2f °C", period, event.max_diff_c)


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
        nargs="+",
        help="sysid джерел, за замовчуванням усі з файлу",
    )
    arg_parser.add_argument("--plot", default=DEFAULT_PLOT_PATH,
                            help="куди зберегти графік (%(default)s)")
    arg_parser.add_argument("--events", default=DEFAULT_EVENTS_PATH,
                            help="куди зберегти журнал подій (%(default)s)")
    args = arg_parser.parse_args(argv)
    if args.threshold < 0:
        arg_parser.error("--threshold має бути >= 0")
    if args.step_ms <= 0:
        arg_parser.error("--step-ms має бути > 0")
    if args.end_ms < 0 or args.end_ms % args.step_ms != 0:
        arg_parser.error("--end-ms має бути >= 0 і кратним --step-ms")
    if args.sysids is not None:
        args.sysids = list(dict.fromkeys(args.sysids))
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


def plot_grid(
    grid: TemperatureGrid, events: list[Event], path: str | Path, title: str, threshold_c: float
) -> None:
    """Графік температур і смуги подій. None -> NaN, щоб лінія рвалась"""
    matplotlib.use("Agg")  # без вікна, тільки файл

    times_s = [t / 1000 for t in grid.times_ms]
    figure, axes = plt.subplots(figsize=(12, 5))
    colors: dict[int, Any] = {}
    for sysid, values in grid.temperatures_c.items():
        nan_values = [float("nan") if v is None else v for v in values]
        (line,) = axes.plot(times_s, nan_values, marker=".", markersize=3, label=f"SYSID {sysid}")
        colors[sysid] = line.get_color()

    labeled: set[str] = set()
    for event in events:
        label: str = f"GAP SYSID {event.sysid}" if event.kind == "GAP" else f"DIFF ≥ {threshold_c:g} °C"
        axes.axvspan(
            event.start_ms / 1000, event.end_ms / 1000,
            color=colors[event.sysid] if event.sysid is not None else "red",
            alpha=0.2 if event.kind == "GAP" else 0.25,
            hatch="//" if event.kind == "GAP" else None,
            label=None if label in labeled else label,
        )
        labeled.add(label)

    axes.set_title(title)
    axes.set_xlabel("Час, с")
    axes.set_ylabel("Температура, °C")
    axes.grid(True)
    axes.legend()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=120)
    plt.close(figure)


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
    grid = build_grid(sources, args.sysids or sorted(sources), args.step_ms, args.end_ms)
    log_grid(grid)
    log_summary(stats)
    for sysid, source in sources.items():
        logger.info(
            "SYSID %d: унікальних вимірювань %d, дублікатів %d",
            sysid,
            len(source.unique),
            source.duplicates,
        )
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

    events = find_events(grid, args.threshold)
    for event in events:
        log_event(event)
    logger.info("Подій: %d (GAP %d, DIFF %d)", len(events),
                sum(e.kind == "GAP" for e in events), sum(e.kind == "DIFF" for e in events))
    try:
        write_events_csv(events, args.events)
    except OSError as error:
        logger.error("не вдалося записати %s: %s", args.events, error)
        return 1
    logger.info("Події записано: %s", args.events)
    try:
        title = f"{Path(args.csv_path).name}, поріг {args.threshold:g} °C"
        plot_grid(grid, events, args.plot, title, args.threshold)
    except OSError as error:
        logger.error("не вдалося записати %s: %s", args.plot, error)
        return 1
    logger.info("Графік записано: %s", args.plot)
    return 0


if __name__ == "__main__":
    sys.exit(main())
