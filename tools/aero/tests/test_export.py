import dataclasses
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from acs5_aero import export
from acs5_aero.barrowman import fin_cp_x
from acs5_aero.errors import AeroError
from acs5_aero.export import MACH_GRID, _aero_row, _mass_row, read_aero, write_aero
from acs5_aero.motor import Motor
from acs5_aero.rocket import Rocket
from acs5_aero.roll import fin_mac_radius_m, roll_forcing_per_fin

AERO_COLUMNS = [
    "mach",
    "nose_cna",
    "nose_x_cp_m",
    "tail_cna",
    "tail_x_cp_m",
    "canard_fin_cna",
    "tail_clp",
    "canard_clp",
    "canard_roll_forcing",
    "tail_roll_forcing",
    "cd_off",
    "cd_on",
]
MASS_COLUMNS = ["t_s", "thrust_n", "mass_kg", "x_cg_m", "ixx_kgm2", "iyy_kgm2"]


@pytest.fixture(scope="module")
def aero_path(nominal_rocket: Rocket, nominal_motor: Motor, tmp_path_factory: pytest.TempPathFactory) -> Path:
    path = tmp_path_factory.mktemp("aero") / "nominal.aero"
    write_aero(nominal_rocket, nominal_motor, path)
    return path


@pytest.fixture(scope="module")
def data(aero_path: Path) -> dict[str, Any]:
    return read_aero(aero_path)


def test_first_line_is_magic_and_version(aero_path: Path) -> None:
    assert aero_path.read_text().splitlines()[0] == "acs5_aero 3"


def test_mach_grid() -> None:
    assert MACH_GRID.tolist() == [k / 20 for k in range(17)]


def test_scalars_round_trip(data: dict[str, Any], nominal_rocket: Rocket) -> None:
    c = nominal_rocket.canards
    r = nominal_rocket.body.diameter_m / 2
    assert data["name"] == "nominal"
    assert data["ref_diameter_m"] == nominal_rocket.ref_diameter_m
    assert data["ref_area_m2"] == nominal_rocket.ref_area_m2
    assert data["length_m"] == nominal_rocket.nose.length_m + nominal_rocket.body.length_m
    assert data["rail_length_m"] == nominal_rocket.launch.rail_length_m
    assert data["site_altitude_m"] == nominal_rocket.launch.site_altitude_m
    assert data["canard_max_deflection_deg"] == c.max_deflection_deg
    assert data["canard_stall_deg"] == c.stall_deg
    assert data["canard_x_cp_m"] == fin_cp_x(c.fins)
    assert data["canard_mac_radius_m"] == fin_mac_radius_m(c.fins, r)


def test_aero_table_round_trips_bit_exact(data: dict[str, Any], nominal_rocket: Rocket, nominal_motor: Motor) -> None:
    table = data["aero"]
    assert list(table) == AERO_COLUMNS
    for i, mach in enumerate(MACH_GRID):
        assert [float(table[c][i]) for c in AERO_COLUMNS] == _aero_row(nominal_rocket, nominal_motor, float(mach))


def test_mass_table_round_trips_bit_exact(data: dict[str, Any], nominal_rocket: Rocket, nominal_motor: Motor) -> None:
    table = data["mass"]
    assert list(table) == MASS_COLUMNS
    t = table["t_s"]
    assert t[0] == 0.0
    assert t[-1] == nominal_motor.burn_time_s
    assert np.all(np.diff(t) > 0.0)
    for i, ti in enumerate(t):
        assert [float(table[c][i]) for c in MASS_COLUMNS] == _mass_row(nominal_rocket, nominal_motor, float(ti))


def test_mass_table_holds_rasp_points_and_grid(data: dict[str, Any], nominal_motor: Motor) -> None:
    t = set(data["mass"]["t_s"].tolist())
    assert set(nominal_motor.t_s.tolist()) <= t
    grid = [k / 20 for k in range(int(nominal_motor.burn_time_s * 20) + 1)]
    assert set(grid) <= t
    assert len(t) == len(set(nominal_motor.t_s.tolist()) | set(grid))


def test_tail_damps_roll_more_than_canards(data: dict[str, Any]) -> None:
    aero = data["aero"]
    assert np.all(aero["tail_clp"] < aero["canard_clp"])
    assert np.all(aero["canard_clp"] < 0.0)


def test_tail_cant_forcing_is_per_fin_forcing_times_fin_count(data: dict[str, Any], nominal_rocket: Rocket) -> None:
    tail = nominal_rocket.tail
    want = [tail.count * roll_forcing_per_fin(tail, nominal_rocket, float(m)) for m in MACH_GRID]
    assert data["aero"]["tail_roll_forcing"].tolist() == want
    assert np.all(data["aero"]["tail_roll_forcing"] > data["aero"]["canard_roll_forcing"])


def test_burning_motor_lowers_drag(data: dict[str, Any]) -> None:
    assert np.all(data["aero"]["cd_on"] < data["aero"]["cd_off"])


def test_mass_never_increases(data: dict[str, Any]) -> None:
    assert np.all(np.diff(data["mass"]["mass_kg"]) <= 0.0)


def test_last_thrust_is_motor_thrust_at_burnout(data: dict[str, Any], nominal_motor: Motor) -> None:
    assert data["mass"]["thrust_n"][-1] == nominal_motor.thrust(nominal_motor.burn_time_s)


def _rewrite(src: Path, dst: Path, old: str, new: str, count: int = 1) -> Path:
    text = src.read_text()
    assert old in text
    dst.write_text(text.replace(old, new, count))
    return dst


def test_read_rejects_wrong_version(aero_path: Path, tmp_path: Path) -> None:
    bad = _rewrite(aero_path, tmp_path / "v.aero", "acs5_aero 3\n", "acs5_aero 2\n")
    with pytest.raises(AeroError, match="version"):
        read_aero(bad)


def test_read_rejects_malformed_line(aero_path: Path, tmp_path: Path) -> None:
    bad = _rewrite(aero_path, tmp_path / "m.aero", "ref_area_m2 ", "ref_area_m2 x")
    with pytest.raises(AeroError, match=r"m\.aero:\d+"):
        read_aero(bad)


def test_read_rejects_comma_decimal(aero_path: Path, tmp_path: Path) -> None:
    lines = aero_path.read_text().splitlines(keepends=True)
    i = next(k for k, line in enumerate(lines) if line.startswith("ref_diameter_m "))
    lines[i] = "ref_diameter_m 0,098\n"
    bad = tmp_path / "c.aero"
    bad.write_text("".join(lines))
    with pytest.raises(AeroError):
        read_aero(bad)


def test_read_rejects_row_count_mismatch(aero_path: Path, tmp_path: Path) -> None:
    bad = _rewrite(aero_path, tmp_path / "r.aero", "table aero 17\n", "table aero 18\n")
    with pytest.raises(AeroError, match="row"):
        read_aero(bad)


def _replace_line(src: Path, dst: Path, index: int, line: str) -> Path:
    lines = src.read_text().splitlines()
    lines[index] = line
    dst.write_text("\n".join(lines) + "\n")
    return dst


def _row_index(path: Path, table: str, row: int) -> int:
    lines = path.read_text().splitlines()
    return lines.index(next(line for line in lines if line.startswith(f"table {table} "))) + 2 + row


def test_read_accepts_shorter_aero_table(aero_path: Path, tmp_path: Path) -> None:
    lines = aero_path.read_text().splitlines()
    del lines[_row_index(aero_path, "aero", 16)]
    lines[lines.index("table aero 17")] = "table aero 16"
    shorter = tmp_path / "s.aero"
    shorter.write_text("\n".join(lines) + "\n")
    assert read_aero(shorter)["aero"]["mach"][-1] == 0.75


@pytest.mark.parametrize(
    ("table", "row", "value"),
    [("aero", 0, "0.05"), ("aero", 3, "0.3"), ("mass", 0, "0.01"), ("mass", 2, "0.0")],
)
def test_read_rejects_bad_key_column(aero_path: Path, tmp_path: Path, table: str, row: int, value: str) -> None:
    i = _row_index(aero_path, table, row)
    fields = aero_path.read_text().splitlines()[i].split(" ")
    fields[0] = value
    bad = _replace_line(aero_path, tmp_path / "k.aero", i, " ".join(fields))
    with pytest.raises(AeroError, match=rf"{table}\.(mach|t_s) must start at 0\.0 and increase strictly"):
        read_aero(bad)


def test_read_rejects_truncated_file(aero_path: Path, tmp_path: Path) -> None:
    bad = tmp_path / "t.aero"
    bad.write_text(aero_path.read_text().rsplit("end\n", 1)[0])
    with pytest.raises(AeroError):
        read_aero(bad)


def test_read_rejects_trailing_content(aero_path: Path, tmp_path: Path) -> None:
    bad = tmp_path / "x.aero"
    bad.write_text(aero_path.read_text() + "extra 1.0\n")
    with pytest.raises(AeroError):
        read_aero(bad)


def test_write_rejects_name_longer_than_the_c_reader_takes(
    nominal_rocket: Rocket, nominal_motor: Motor, tmp_path: Path
) -> None:
    rocket = dataclasses.replace(nominal_rocket, name="r" * 64)
    with pytest.raises(AeroError, match="longer than 63"):
        write_aero(rocket, nominal_motor, tmp_path / "long.aero")


def test_write_rejects_more_rows_than_the_c_reader_takes(
    nominal_rocket: Rocket, nominal_motor: Motor, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(export, "MAX_ROWS", 10)
    with pytest.raises(AeroError, match="at most 10"):
        write_aero(nominal_rocket, nominal_motor, tmp_path / "rows.aero")
