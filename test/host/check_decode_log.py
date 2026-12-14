"""Decode the sample written by test_log_record and check it field by field."""

import math
import pathlib
import struct
import sys
import zlib
from typing import Any

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "tools"))
import decode_log


def _drain(buf: bytes) -> tuple[list[list[decode_log.Cell]], tuple[int, int, int, int]]:
    """Decode buf; return (rows, (records, seq gaps, corrupt bytes, tail bytes))."""
    stats = decode_log.Stats()
    rows = list(decode_log.decode(buf, stats))
    return rows, (stats.records, stats.seq_missing, stats.corrupt_bytes, stats.tail_bytes)


def _sealed(body: bytes) -> bytes:
    """body followed by its CRC-32, as a record ends."""
    return body + struct.pack("<I", zlib.crc32(body))


buf = pathlib.Path(sys.argv[1]).read_bytes()

# Every logged enum value the firmware names, and no other, has the same name in the decoder.
c_tables: dict[str, dict[int, str]] = {"state": {}, "ctrl_phase": {}, "ctrl_arm": {}}
for line in pathlib.Path(sys.argv[2]).read_text().splitlines():
    table, value, name = line.split(" ")
    c_tables[table][int(value)] = name
py_tables = {"state": decode_log.STATES, "ctrl_phase": decode_log.PHASES, "ctrl_arm": decode_log.ARM_STATES}
for table, names in c_tables.items():
    assert names and names == py_tables[table], (table, names, py_tables[table])

raw, (records, gaps, corrupt, tail) = _drain(buf)
rows: list[dict[str, Any]] = [dict(zip(decode_log.COLUMNS, r, strict=True)) for r in raw]

assert len(decode_log.COLUMNS) == len(set(decode_log.COLUMNS))
assert (records, gaps, corrupt, tail) == (3, 1, 0, 1024), (records, gaps, corrupt, tail)
full_stats = decode_log.Stats()
_ = list(decode_log.decode(buf, full_stats))
assert full_stats.foreign_records == 2, full_stats
assert all(r["boot_id"] == 0xB0070001 for r in rows)
assert [r["seq"] for r in rows] == [0, 1, 3]
assert [r["pos_z_m"] for r in rows] == [100.0, 101.0, 102.0]
assert all(r["state"] == "FREE_FLT" and r["gnss_fix"] == 1 and r["rate_fresh"] == 1 for r in rows)
assert all(
    abs(r["eul_z_deg"] - math.degrees(0.5)) < 1e-4
    and abs(r["roll_twist_deg"] - math.degrees(0.5)) < 1e-4
    and r["eul_x_deg"] == 0.0
    and r["eul_y_deg"] == 0.0
    for r in rows
)
assert all(abs(r["q_w"] - math.cos(0.25)) < 1e-6 and abs(r["q_z"] - math.sin(0.25)) < 1e-6 for r in rows)
for axis, column in ((1, "eul_x_deg"), (2, "eul_y_deg")):
    q = [math.cos(0.125), 0.0, 0.0, 0.0]
    q[axis] = math.sin(0.125)
    cells: dict[str, Any] = dict(
        zip(
            ("q_w", "q_x", "q_y", "q_z", "eul_x_deg", "eul_y_deg", "eul_z_deg", "roll_twist_deg"),
            decode_log._attitude(q),
            strict=True,
        )
    )
    assert abs(cells[column] - math.degrees(0.25)) < 1e-9 and abs(cells["roll_twist_deg"]) < 1e-9, cells
assert rows[0]["gnss_lat_1e7"] == 521234567 and rows[0]["gyro_bias_n"] == 12345
assert rows[2]["log_dropped"] == 1 and rows[2]["tick_ms"] == 1016 and rows[2]["t_s"] == 1.016
assert [r["spi_errors"] for r in rows] == [3, 4, 5] and rows[0]["gnss_errors"] == 70000
assert all(r["ctrl_phase"] == "HOLD" and r["lock_open"] == 1 for r in rows)
assert [r["launch_confirmed"] for r in rows] == [0, 1, 1]
for col, rad in (
    ("tilt_sp_x_deg", 0.125),
    ("tilt_sp_y_deg", -0.0625),
    ("tilt_meas_x_deg", 0.25),
    ("tilt_meas_y_deg", -0.375),
    ("rate_sp_x_dps", 0.5),
    ("rate_sp_y_dps", -0.75),
    ("rate_sp_z_dps", 1.25),
    ("fin_cmd_0_deg", 0.03125),
    ("fin_cmd_1_deg", -0.046875),
    ("fin_cmd_2_deg", 0.0625),
    ("fin_cmd_3_deg", -0.09375),
):
    assert all(abs(r[col] - math.degrees(rad)) < 1e-4 for r in rows), col
assert [r["fin_us_0"] for r in rows] == [1500, 1501, 1502]
assert (rows[0]["fin_us_1"], rows[0]["fin_us_2"], rows[0]["fin_us_3"]) == (1400, 1600, 1550)
assert all(r["qbar_pa"] == 12345.5 for r in rows)
assert all(r["ctrl_arm"] == "SPENT" and r["gnss_sv"] == 9 and r["false_launches"] == 1 for r in rows)
assert all((r["pos_x_m"], r["pos_y_m"]) == (-1.5, 2.5) for r in rows)
assert all(r["gnss_lon_1e7"] == 170000001 and r["gnss_h_msl_mm"] == 123456 and r["log_errors"] == 4 for r in rows)
for cols, base in (
    (("vel_x_mps", "vel_y_mps", "vel_z_mps"), 10.5),
    (("acc_x_mps2", "acc_y_mps2", "acc_z_mps2"), 20.5),
    (("accel_raw_x_mps2", "accel_raw_y_mps2", "accel_raw_z_mps2"), 40.5),
    (("mag_raw_x_ut", "mag_raw_y_ut", "mag_raw_z_ut"), 60.5),
    (("baro_alt_m", "baro_press_pa", "baro_temp_c"), 70.5),
    (("gnss_n_m", "gnss_e_m", "gnss_d_m"), 80.5),
    (("gnss_vn_mps", "gnss_ve_mps", "gnss_vd_mps"), 90.5),
):
    assert all([r[c] for c in cols] == [base, base + 1, base + 2] for r in rows), cols
for cols, base in (
    (("ang_vel_x_dps", "ang_vel_y_dps", "ang_vel_z_dps"), 30.5),
    (("gyro_raw_x_dps", "gyro_raw_y_dps", "gyro_raw_z_dps"), 50.5),
):
    assert all(abs(r[c] - math.degrees(base + k)) < 1e-9 for r in rows for k, c in enumerate(cols)), cols
# A preallocated tail holds whatever the card held; a damaged record mid-file is corrupt.
rec = decode_log.SIZE
dirty = bytearray(buf[: 3 * rec]) + bytes((i * 37 + 11) & 0xFF for i in range(4096))
_, (records, gaps, corrupt, tail) = _drain(bytes(dirty))
assert (records, corrupt, tail) == (3, 0, 4096), (records, corrupt, tail)
damaged = bytearray(buf[: 3 * rec])
damaged[rec + 50] ^= 0xFF
_, (records, gaps, corrupt, tail) = _drain(bytes(damaged))
assert (records, corrupt, tail) == (2, rec, 0), (records, corrupt, tail)
# Version 2 records, and a current layout labelled version 2, are not decoded.
V2_SIZE = 212
v2_head = struct.pack("<IHHII", decode_log.MAGIC, 2, V2_SIZE, 2, 1008)
v2 = _sealed(v2_head + bytes(V2_SIZE - len(v2_head) - 4))
assert len(v2) == V2_SIZE
relabelled = bytearray(buf[: rec - 4])
relabelled[4:6] = struct.pack("<H", 2)
mixed = v2 + buf[:rec] + _sealed(bytes(relabelled)) + buf[rec : 3 * rec]
_, (records, gaps, corrupt, tail) = _drain(mixed)
assert (records, corrupt, tail) == (3, V2_SIZE + rec, 0), (records, corrupt, tail)
assert decode_log.other_versions(v2 * 2) == {2}
assert decode_log.other_versions(buf) == set()
print("decode_log: OK")
