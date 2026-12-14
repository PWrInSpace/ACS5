import dataclasses
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from helpers import read_aero

from acs5_aero import export
from acs5_aero.barrowman import fin_cp_x
from acs5_aero.errors import AeroError
from acs5_aero.export import MACH_GRID, _aero_row, _mass_row, write_aero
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
