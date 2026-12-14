"""The .aero file: aerodynamic and mass tables of a rocket for the host simulator (docs/aero_format.md)."""

import math
import re
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from acs5_aero.barrowman import MACH_MAX, fin_cp_x, fin_set_normal, fin_single_cna, nose_normal
from acs5_aero.drag import drag
from acs5_aero.errors import AeroError
from acs5_aero.mass import mass_props
from acs5_aero.motor import Motor
from acs5_aero.rocket import NAME_PATTERN, Rocket, check_name
from acs5_aero.roll import fin_mac_radius_m, roll_damping, roll_forcing_per_fin

FORMAT_VERSION = 3
MAX_NAME_CHARS = 63  # limits of the C reader, test/host/sim/aero_file.h
MAX_ROWS = 256
MAGIC = "acs5_aero"
# Grids are k / 20, the doubles nearest to multiples of 0.05; k * 0.05 or linspace drifts off them.
_GRID_STEPS_PER_UNIT = 20
MACH_GRID = np.arange(round(MACH_MAX * _GRID_STEPS_PER_UNIT) + 1) / _GRID_STEPS_PER_UNIT
MACH_GRID.flags.writeable = False

SCALARS = (
    "name",
    "ref_diameter_m",
    "ref_area_m2",
    "length_m",
    "rail_length_m",
    "site_altitude_m",
    "canard_max_deflection_deg",
    "canard_stall_deg",
    "canard_x_cp_m",
    "canard_mac_radius_m",
)
AERO_COLUMNS = (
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
)
MASS_COLUMNS = ("t_s", "thrust_n", "mass_kg", "x_cg_m", "ixx_kgm2", "iyy_kgm2")
TABLES = (("aero", AERO_COLUMNS), ("mass", MASS_COLUMNS))

_FLOAT = re.compile(r"[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?")
_COUNT = re.compile(r"\d+")


def _aero_row(rocket: Rocket, motor: Motor, mach: float) -> list[float]:
    radius = rocket.body_radius_m
    canards = rocket.canards.fins
    nose = nose_normal(rocket, mach)
    tail = fin_set_normal(rocket.tail, rocket, mach)
    altitude = rocket.launch.site_altitude_m
    return [
        mach,
        nose.cna_per_rad,
        nose.x_cp_m,
        tail.cna_per_rad,
        tail.x_cp_m,
        fin_single_cna(canards, radius, rocket.ref_area_m2, mach),
        roll_damping(rocket.tail, rocket, mach),
        roll_damping(canards, rocket, mach),
        roll_forcing_per_fin(canards, rocket, mach),
        rocket.tail.count * roll_forcing_per_fin(rocket.tail, rocket, mach),
        drag(rocket, motor, mach, altitude, motor_on=False).total,
        drag(rocket, motor, mach, altitude, motor_on=True).total,
    ]


def mass_times(motor: Motor) -> NDArray[np.float64]:
    """Sorted times of the mass table: the RASP points and a 0.05 s grid, both up to burn_time_s."""
    burn = motor.burn_time_s
    grid = np.arange(math.floor(burn * _GRID_STEPS_PER_UNIT) + 1) / _GRID_STEPS_PER_UNIT
    return np.unique(np.concatenate([grid[grid <= burn], motor.t_s]))


def _mass_row(rocket: Rocket, motor: Motor, t: float) -> list[float]:
    props = mass_props(rocket, motor, t)
    return [t, motor.thrust(t), props.mass_kg, props.x_cg_m, props.ixx_kgm2, props.iyy_kgm2]


def _number(value: float, what: str) -> str:
    value = float(value)
    if not math.isfinite(value):
        raise AeroError(f"{what} = {value!r} is not finite")
    return repr(value)


def write_aero(rocket: Rocket, motor: Motor, path: Path) -> None:
    """Compute the tables of the rocket with the motor and write them to path as a .aero file."""
    path = Path(path)
    check_name(rocket.name, AeroError)
    if len(rocket.name) > MAX_NAME_CHARS:
        raise AeroError(f"name {rocket.name!r} is longer than {MAX_NAME_CHARS} characters")
    canards = rocket.canards
    scalars: dict[str, str | int | float] = {
        "name": rocket.name,
        "ref_diameter_m": rocket.ref_diameter_m,
        "ref_area_m2": rocket.ref_area_m2,
        "length_m": rocket.length_m,
        "rail_length_m": rocket.launch.rail_length_m,
        "site_altitude_m": rocket.launch.site_altitude_m,
        "canard_max_deflection_deg": canards.max_deflection_deg,
        "canard_stall_deg": canards.stall_deg,
        "canard_x_cp_m": fin_cp_x(canards.fins),
        "canard_mac_radius_m": fin_mac_radius_m(canards.fins, rocket.body_radius_m),
    }
    rows = {
        "aero": [_aero_row(rocket, motor, float(m)) for m in MACH_GRID],
        "mass": [_mass_row(rocket, motor, float(t)) for t in mass_times(motor)],
    }

    for name, table in rows.items():
        if len(table) > MAX_ROWS:
            raise AeroError(f"table {name}: {len(table)} rows, at most {MAX_ROWS}")

    lines = [f"{MAGIC} {FORMAT_VERSION}"]
    for key in SCALARS:
        value = scalars[key]
        text = _number(value, key) if isinstance(value, float) else str(value)
        lines.append(f"{key} {text}")
    for name, columns in TABLES:
        lines.append(f"table {name} {len(rows[name])}")
        lines.append(" ".join(columns))
        lines.extend(
            " ".join(_number(v, f"{name}.{c}") for v, c in zip(row, columns, strict=True)) for row in rows[name]
        )
        lines.append("end")

    # A reader never sees a half-written file: write beside it, then rename over it.
    partial = path.with_name(path.name + ".partial")
    try:
        partial.write_bytes(("\n".join(lines) + "\n").encode("ascii"))
        partial.replace(path)
    except OSError as e:
        partial.unlink(missing_ok=True)
        raise AeroError(f"{path}: {e}") from e


class _Reader:
    def __init__(self, path: Path, text: str) -> None:
        if not text.endswith("\n"):
            raise AeroError(f"{path}: missing newline at end of file")
        self._path = path
        self._lines = text[:-1].split("\n")
        self._n = 0

    def error(self, message: str) -> AeroError:
        return AeroError(f"{self._path}:{self._n}: {message}")

    def fields(self, count: int, what: str) -> list[str]:
        if self._n >= len(self._lines):
            raise AeroError(f"{self._path}: unexpected end of file, expected {what}")
        line = self._lines[self._n]
        self._n += 1
        fields = line.split(" ")
        if len(fields) != count or "" in fields:
            raise self.error(f"expected {what}, got {line!r}")
        return fields

    def number(self, text: str, what: str) -> float:
        if not _FLOAT.fullmatch(text):
            raise self.error(f"{what}: {text!r} is not a decimal number")
        value = float(text)
        if not math.isfinite(value):
            raise self.error(f"{what}: {text!r} is not finite")
        return value

    def count(self, text: str, what: str) -> int:
        if not _COUNT.fullmatch(text):
            raise self.error(f"{what}: {text!r} is not a non-negative integer")
        return int(text)

    def finish(self) -> None:
        if self._n != len(self._lines):
            self._n += 1
            raise self.error("content after the last table")


def read_aero(path: Path) -> dict[str, Any]:
    """Read a .aero file into scalars and tables (column name -> array); raises AeroError."""
    path = Path(path)
    try:
        text = path.read_bytes().decode("ascii")
    except (OSError, UnicodeDecodeError) as e:
        raise AeroError(f"{path}: {e}") from e
    r = _Reader(path, text)

    magic, version = r.fields(2, f"'{MAGIC} <version>'")
    if magic != MAGIC:
        raise r.error(f"not a .aero file (starts with {magic!r})")
    if r.count(version, "format version") != FORMAT_VERSION:
        raise r.error(f"unsupported format version {version}, expected {FORMAT_VERSION}")
    result: dict[str, Any] = {}

    for key in SCALARS:
        got, text = r.fields(2, f"'{key} <value>'")
        if got != key:
            raise r.error(f"expected key {key!r}, got {got!r}")
        if key == "name":
            if not NAME_PATTERN.fullmatch(text):
                raise r.error(f"{key}: {text!r} is not printable ASCII")
            result[key] = text
        else:
            result[key] = r.number(text, key)

    for name, columns in TABLES:
        word, got, rows_text = r.fields(3, f"'table {name} <rows>'")
        if (word, got) != ("table", name):
            raise r.error(f"expected 'table {name} <rows>', got '{word} {got}'")
        rows = r.count(rows_text, f"table {name} row count")
        if r.fields(len(columns), f"{name} header") != list(columns):
            raise r.error(f"{name} header must be '{' '.join(columns)}'")
        data = np.empty((rows, len(columns)))
        for i in range(rows):
            fields = r.fields(len(columns), f"{name} row {i + 1} of {rows} ({len(columns)} numbers)")
            data[i] = [r.number(f, f"{name}.{c}") for f, c in zip(fields, columns, strict=True)]
        if r.fields(1, f"'end' after {rows} {name} rows") != ["end"]:
            raise r.error(f"expected 'end' after {rows} {name} rows")
        result[name] = {c: data[:, j].copy() for j, c in enumerate(columns)}

    r.finish()

    for name, columns in TABLES:
        key = result[name][columns[0]]
        if len(key) < 2 or key[0] != 0.0 or not np.all(np.diff(key) > 0.0):
            raise AeroError(f"{path}: {name}.{columns[0]} must start at 0.0 and increase strictly over at least 2 rows")
    return result
