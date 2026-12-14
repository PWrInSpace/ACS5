#!/usr/bin/env python3
"""Decode an ACS5 binary flight log (LOG_NNN.BIN) into CSV.

Record layout: Core/Inc/log/log_record.h, described in docs/log_format.md.
"""

import argparse
import csv
import math
import struct
import sys
import zlib
from collections.abc import Callable, Iterator, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, NamedTuple, TextIO

Cell = int | float | str
Convert = Callable[[Sequence[Any]], list[Cell]]

MAGIC = 0x474C3541
VERSION = 5
SIZE = 254

STATES = {0: "STANDBY", 1: "ACCEL", 2: "FREE_FLT", 3: "FALLING", 4: "RECOVERY"}
PHASES = {0: "IDLE", 1: "VERTICAL", 2: "TILT", 3: "HOLD", 4: "RETURN", 5: "ABORT", 6: "ROLL_HOLD"}
ARM_STATES = {0: "PREARM", 1: "ARMED", 2: "SPENT"}


class Field(NamedTuple):
    """One record field: struct code, raw value count, CSV columns, raw-to-cells conversion."""

    code: str
    width: int
    names: tuple[str, ...]
    convert: Convert


def _plain(code: str, *names: str) -> Field:
    return Field(code, len(names), names, list)


def _degrees(*names: str) -> Field:
    return Field("f", len(names), names, lambda v: [math.degrees(x) for x in v])


def _named(names: dict[int, str], column: str) -> Field:
    return Field("B", 1, (column,), lambda v: [names[v[0]] if v[0] in names else v[0]])


def _attitude(q: Sequence[float]) -> list[Cell]:
    """q (w, x, y, z), then ZYX Euler angles and the twist about body Z, in degrees."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    twist = math.remainder(2 * math.atan2(z, w), 2 * math.pi)
    return [w, x, y, z, *(math.degrees(a) for a in (roll, pitch, yaw, twist))]


_FLAG_NAMES = (
    "gnss_fix",
    "accel_clipped",
    "gyro_clipped_x",
    "gyro_clipped_y",
    "gyro_clipped_z",
    "rate_fresh",
    "lock_open",
    "launch_confirmed",
)

HEADER = "IHH"
FIELDS = (
    Field("I", 3, ("seq", "boot_id", "tick_ms", "t_s"), lambda v: [*v, v[2] / 1000]),
    _named(STATES, "state"),
    _named(PHASES, "ctrl_phase"),
    _named(ARM_STATES, "ctrl_arm"),
    Field("B", 1, _FLAG_NAMES, lambda v: [(v[0] >> b) & 1 for b in range(len(_FLAG_NAMES))]),
    _plain(
        "f",
        "pos_x_m",
        "pos_y_m",
        "pos_z_m",
        "vel_x_mps",
        "vel_y_mps",
        "vel_z_mps",
        "acc_x_mps2",
        "acc_y_mps2",
        "acc_z_mps2",
    ),
    Field("f", 4, ("q_w", "q_x", "q_y", "q_z", "eul_x_deg", "eul_y_deg", "eul_z_deg", "roll_twist_deg"), _attitude),
    _degrees("ang_vel_x_dps", "ang_vel_y_dps", "ang_vel_z_dps"),
    _plain("f", "accel_raw_x_mps2", "accel_raw_y_mps2", "accel_raw_z_mps2"),
    _degrees("gyro_raw_x_dps", "gyro_raw_y_dps", "gyro_raw_z_dps"),
    _plain("f", "mag_raw_x_ut", "mag_raw_y_ut", "mag_raw_z_ut", "baro_alt_m", "baro_press_pa", "baro_temp_c"),
    _degrees(
        "tilt_sp_x_deg",
        "tilt_sp_y_deg",
        "tilt_meas_x_deg",
        "tilt_meas_y_deg",
        "rate_sp_x_dps",
        "rate_sp_y_dps",
        "rate_sp_z_dps",
        "fin_cmd_0_deg",
        "fin_cmd_1_deg",
        "fin_cmd_2_deg",
        "fin_cmd_3_deg",
    ),
    _plain("H", "fin_us_0", "fin_us_1", "fin_us_2", "fin_us_3"),
    _plain("f", "qbar_pa"),
    _plain("B", "gnss_sv", "false_launches"),
    _plain("f", "gnss_n_m", "gnss_e_m", "gnss_d_m", "gnss_vn_mps", "gnss_ve_mps", "gnss_vd_mps"),
    _plain("i", "gnss_lat_1e7", "gnss_lon_1e7", "gnss_h_msl_mm"),
    _plain("I", "gyro_bias_n", "log_dropped", "log_errors", "spi_errors", "gnss_errors"),
)
RECORD = struct.Struct("<" + HEADER + "".join(f"{f.width}{f.code}" for f in FIELDS) + "I")
if RECORD.size != SIZE:
    raise RuntimeError(f"record layout is {RECORD.size} B, expected {SIZE} B")
SEQ = len(HEADER)
BOOT_ID = SEQ + 1

COLUMNS = [name for f in FIELDS for name in f.names]


@dataclass
class Stats:
    """Counters accumulated by decode()."""

    records: int = 0
    seq_missing: int = 0
    seq_backward: int = 0
    foreign_records: int = 0
    corrupt_bytes: int = 0
    tail_bytes: int = 0


def valid(buf: bytes, off: int) -> tuple[Any, ...] | None:
    """Unpacked record at off if its header and CRC check out, else None."""
    if off + SIZE > len(buf):
        return None
    f = RECORD.unpack_from(buf, off)
    if f[0] != MAGIC or f[1] != VERSION or f[2] != SIZE:
        return None
    if zlib.crc32(buf[off : off + SIZE - 4]) != f[-1]:
        return None
    return f


def row(f: tuple[Any, ...]) -> list[Cell]:
    """CSV cells of one unpacked record, in COLUMNS order."""
    cells: list[Cell] = []
    i = SEQ
    for field in FIELDS:
        cells += field.convert(f[i : i + field.width])
        i += field.width
    return cells


def next_valid(buf: bytes, off: int) -> int | None:
    """Offset of the next valid record at or after off, or None."""
    magic = struct.pack("<I", MAGIC)
    while True:
        off = buf.find(magic, off)
        if off < 0 or off + SIZE > len(buf):
            return None
        if valid(buf, off) is not None:
            return off
        off += 1


def other_versions(buf: bytes) -> set[int]:
    """Versions other than VERSION in headers that carry MAGIC."""
    magic = struct.pack("<I", MAGIC)
    found: set[int] = set()
    off = buf.find(magic)
    while 0 <= off <= len(buf) - 6:
        (version,) = struct.unpack_from("<H", buf, off + 4)
        if version != VERSION:
            found.add(version)
        off = buf.find(magic, off + 1)
    return found


def decode(buf: bytes, stats: Stats) -> Iterator[list[Cell]]:
    """Yield CSV rows of the first record's boot, counting into stats; tail_bytes is set once exhausted."""
    off, prev_seq, boot_id = 0, None, None
    while True:
        f = valid(buf, off)
        if f is None:
            nxt = next_valid(buf, off + 1)
            if nxt is None:
                break
            stats.corrupt_bytes += nxt - off
            off = nxt
            continue
        if boot_id is None:
            boot_id = f[BOOT_ID]
        if f[BOOT_ID] != boot_id:
            stats.foreign_records += 1
            off += SIZE
            continue
        seq = f[SEQ]
        if prev_seq is not None:
            if seq > prev_seq + 1:
                stats.seq_missing += seq - prev_seq - 1
            elif seq <= prev_seq:
                stats.seq_backward += 1
        prev_seq = seq
        stats.records += 1
        yield row(f)
        off += SIZE
    stats.tail_bytes = len(buf) - off


def _write(buf: bytes, out: TextIO, stats: Stats) -> None:
    w = csv.writer(out)
    w.writerow(COLUMNS)
    w.writerows(decode(buf, stats))


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    ap.add_argument("log", help="LOG_NNN.BIN from the SD card")
    ap.add_argument("-o", "--output", help="CSV path (default: stdout)")
    args = ap.parse_args(argv)

    path: str = args.log
    try:
        with Path(path).open("rb") as fh:
            buf = fh.read()
        if next_valid(buf, 0) is None:
            older = ", ".join(str(v) for v in sorted(other_versions(buf)))
            hint = f" (found version {older}; this decoder reads version {VERSION})" if older else ""
            print(f"decode_log: {path}: no valid records{hint}", file=sys.stderr)
            return 1
        stats = Stats()
        if args.output:
            path = args.output
            with Path(path).open("w", newline="") as out:
                _write(buf, out, stats)
        else:
            _write(buf, sys.stdout, stats)
    except OSError as e:
        print(f"decode_log: {path}: {e.strerror or e}", file=sys.stderr)
        return 2
    print(
        f"{stats.records} records, {stats.seq_missing} missing by seq, "
        f"{stats.seq_backward} backward seq jumps, {stats.foreign_records} records of earlier boots skipped, "
        f"{stats.corrupt_bytes} corrupt bytes skipped, "
        f"{stats.tail_bytes} unwritten bytes after the last record",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
