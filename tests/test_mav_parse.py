"""Два автотести: пошкоджений CRC і повний ланцюжок від сирих кадрів до подій."""
import logging
import sys
from collections.abc import Iterator
from pathlib import Path

import pytest
from pymavlink.dialects.v20 import common as mavlink2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from mav_parse import CrcCheckDisabledError, FrameError, main, parse_frame


@pytest.fixture(autouse=True)
def _restore_root_level() -> Iterator[None]:
    """main() змінює рівень root-логера; повертаємо назад."""
    level = logging.getLogger().level
    yield
    logging.getLogger().setLevel(level)


def make_frame(sysid: int, time_boot_ms: int, temperature_cdeg: int) -> bytes:
    """Валідний кадр SCALED_PRESSURE від pymavlink."""
    mav = mavlink2.MAVLink(None, srcSystem=sysid, srcComponent=1)
    return bytes(mav.scaled_pressure_encode(time_boot_ms, 1013.25, 0.5, temperature_cdeg).pack(mav))


def flip_byte(frame: bytes, index: int) -> bytes:
    data = bytearray(frame)
    data[index] ^= 0xFF
    return bytes(data)


@pytest.mark.parametrize(
    "bad_index",
    [-1, -3],  # [-1] - байт CRC; [-3] - байт температури (кінець payload)
    ids=["crc_byte", "payload_byte"],
)
def test_corrupted_crc_rejected(bad_index: int, monkeypatch: pytest.MonkeyPatch) -> None:
    frame = make_frame(sysid=11, time_boot_ms=1000, temperature_cdeg=2210)
    message = parse_frame(frame)
    assert (message.time_boot_ms, message.temperature) == (1000, 2210)

    bad_frame = flip_byte(frame, bad_index)
    with pytest.raises(FrameError) as excinfo:
        parse_frame(bad_frame)
    assert excinfo.value.reason == "crc"

    # MAV_IGNORE_CRC (навіть "0") вимикає перевірку в pymavlink . має бути помилка
    monkeypatch.setattr(mavlink2, "MAVLINK_IGNORE_CRC", "0")
    with pytest.raises(CrcCheckDisabledError):
        parse_frame(bad_frame)


def test_raw_frames_to_events(tmp_path: Path) -> None:
    # (rx_ms, sysid, time_boot_ms, temperature_cdeg, crc_зіпсований)
    rows = [
        (10, 11, 0, 2000, False),
        (11, 22, 0, 2000, False),
        (510, 11, 500, 2000, False),
        (511, 22, 500, 2199, False),  # різниця 1.99 - події немає
        (1010, 22, 1000, 2000, False),
        (1011, 11, 1000, 2000, True),  # зіпсований CRC: не має закрити GAP SYSID 11
        (2010, 11, 2000, 2000, False),  # приїхав раніше за 1500 (порядок порушено)
        (2011, 22, 2000, 2200, False),  # різниця рівно 2.00 - DIFF
        (2020, 11, 1500, 2000, False),
        (2021, 22, 1500, 2000, False),
        (2510, 11, 2500, 2000, False),
        (2511, 22, 2500, 2250, False),  # різниця 2.50 - DIFF продовжується
        (2600, 22, 2500, 2250, False),  # точна копія попереднього кадру
    ]
    lines = ["rx_ms,frame_hex"]
    for rx_ms, sysid, time_boot_ms, temperature_cdeg, corrupted in rows:
        frame = make_frame(sysid, time_boot_ms, temperature_cdeg)
        if corrupted:
            frame = flip_byte(frame, -1)
        lines.append(f"{rx_ms},{frame.hex()}")
    csv_path = tmp_path / "in.csv"
    csv_path.write_text("\n".join(lines) + "\n")
    events_path = tmp_path / "events.csv"

    exit_code = main([
        str(csv_path), "--end-ms", "2500", "--events", str(events_path),
        "--plot", str(tmp_path / "plot.png"), "--log-level", "WARNING",
    ])

    assert exit_code == 0
    assert events_path.read_text() == (
        "event,start_s,end_s,sysid,max_abs_diff_c\n"
        "GAP,1.0,1.5,11,\n"
        "DIFF,2.0,3.0,,2.50\n"
    )
