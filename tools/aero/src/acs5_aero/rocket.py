"""Rocket description and its TOML loader."""

import difflib
import math
import re
import tomllib
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal, get_args

from acs5_aero.errors import AeroError, RocketFileError
from acs5_aero.motor import Motor

NoseShape = Literal["cone", "ogive", "vonkarman"]
LeadingEdge = Literal["rounded", "square"]
MassShape = Literal["point", "cylinder", "box"]
NOSE_SHAPES: tuple[NoseShape, ...] = get_args(NoseShape)
LEADING_EDGES: tuple[LeadingEdge, ...] = get_args(LeadingEdge)
MASS_SHAPES: tuple[MassShape, ...] = get_args(MassShape)
# The .aero file stores the name as one space-separated field.
NAME_PATTERN = re.compile(r"[!-~]+")


def check_name(name: str, error: type[AeroError]) -> None:
    """Raise error unless name is printable ASCII without whitespace."""
    if not NAME_PATTERN.fullmatch(name):
        raise error(f"name {name!r} must be printable ASCII without whitespace")


@dataclass(frozen=True)
class Nose:
    shape: NoseShape
    length_m: float
    wall_thickness_m: float
    density_kgm3: float


@dataclass(frozen=True)
class Body:
    diameter_m: float
    length_m: float
    wall_thickness_m: float
    density_kgm3: float
    roughness_m: float


@dataclass(frozen=True)
class FinSet:
    count: int
    root_chord_m: float
    tip_chord_m: float
    span_m: float
    sweep_m: float
    thickness_m: float
    x_root_le_m: float
    density_kgm3: float
    leading_edge: LeadingEdge


@dataclass(frozen=True)
class Canards:
    fins: FinSet
    max_deflection_deg: float
    stall_deg: float


@dataclass(frozen=True)
class PointMass:
    name: str
    mass_kg: float
    x_m: float
    shape: MassShape
    radius_m: float = 0.0
    length_m: float = 0.0
    width_m: float = 0.0
    height_m: float = 0.0


@dataclass(frozen=True)
class MassOverride:
    dry_mass_kg: float
    dry_x_cg_m: float


@dataclass(frozen=True)
class Launch:
    rail_length_m: float
    site_altitude_m: float


@dataclass(frozen=True)
class Mission:
    qbar_floor_pa: float


@dataclass(frozen=True)
class Rocket:
    name: str
    nose: Nose
    body: Body
    tail: FinSet
    canards: Canards
    motor_file: Path
    motor_x_aft_m: float
    masses: tuple[PointMass, ...]
    mass_override: MassOverride | None
    launch: Launch
    mission: Mission

    @property
    def ref_diameter_m(self) -> float:
        return self.body.diameter_m

    @property
    def ref_area_m2(self) -> float:
        return math.pi * self.body.diameter_m**2 / 4

    @property
    def length_m(self) -> float:
        return self.nose.length_m + self.body.length_m

    @property
    def body_radius_m(self) -> float:
        return self.body.diameter_m / 2


# Plausibility limits catch unit mistakes (mm for m, g for kg) rather than bound the design.
_MAX_LENGTH_M = 10.0
_MAX_WALL_M = 0.05
_MAX_DENSITY_KGM3 = 20000.0
_MAX_FIN_DIM_M = 1.0
_BODY_DIAMETER_RANGE_M = (0.02, 0.5)
_MAX_ROUGHNESS_M = 1e-3
_TAIL_COUNT_RANGE = (3, 8)
# Four canards in X: the firmware drives exactly four canard servos.
CANARD_COUNT = 4
_MAX_DEFLECTION_DEG = 30.0
_MAX_STALL_DEG = 45.0
_MAX_POINT_MASS_KG = 100.0
_MAX_DRY_MASS_KG = 200.0
_MAX_RAIL_LENGTH_M = 50.0
_SITE_ALTITUDE_RANGE_M = (-500.0, 6000.0)
_MAX_QBAR_FLOOR_PA = 1e5
# Parts flush with the aft end must pass despite rounding in the summed lengths.
_FLUSH_TOL_M = 1e-9


class _Table:
    """Reads keys from one TOML table and rejects keys that were never read."""

    def __init__(self, data: Any, where: str) -> None:
        if not isinstance(data, dict):
            raise RocketFileError(f"{where}: expected a table")
        self._data = data
        self._where = where
        self._used: set[str] = set()

    def _at(self, key: str) -> str:
        return f"{self._where}.{key}" if self._where else key

    def raw(self, key: str) -> Any:
        self._used.add(key)
        if key not in self._data:
            hint = _did_you_mean(key, set(self._data) - self._used, "is it misspelt as")
            raise RocketFileError(f"{self._where or 'top level'}: missing key '{key}'{hint}")
        return self._data[key]

    def number(self, key: str, lo: float, hi: float, *, lo_open: bool = False) -> float:
        value = self.raw(key)
        if isinstance(value, bool) or not isinstance(value, int | float):
            raise RocketFileError(f"{self._at(key)}: expected a number, got {value!r}")
        value = float(value)
        below = value <= lo if lo_open else value < lo
        if not math.isfinite(value) or below or value > hi:
            bracket = "(" if lo_open else "["
            raise RocketFileError(f"{self._at(key)} = {value!r} outside plausible range {bracket}{lo}, {hi}]")
        return value

    def integer(self, key: str, lo: int, hi: int) -> int:
        value = self.raw(key)
        if isinstance(value, bool) or not isinstance(value, int):
            raise RocketFileError(f"{self._at(key)}: expected an integer, got {value!r}")
        if not lo <= value <= hi:
            raise RocketFileError(f"{self._at(key)} = {value} outside allowed range [{lo}, {hi}]")
        return value

    def string(self, key: str) -> str:
        value = self.raw(key)
        if not isinstance(value, str):
            raise RocketFileError(f"{self._at(key)}: expected a string, got {value!r}")
        return value

    def choice[T: str](self, key: str, allowed: tuple[T, ...]) -> T:
        value = self.string(key)
        for option in allowed:
            if value == option:
                return option
        raise RocketFileError(f"{self._at(key)} = {value!r}, expected one of {allowed}")

    def finish(self) -> None:
        unknown = sorted(set(self._data) - self._used)
        if unknown:
            hint = _did_you_mean(unknown[0], self._used, "did you mean")
            raise RocketFileError(f"{self._where or 'top level'}: unknown key(s) {', '.join(unknown)}{hint}")


def _did_you_mean(key: str, candidates: set[str], question: str) -> str:
    match = difflib.get_close_matches(key, sorted(candidates), n=1)
    return f" ({question} '{match[0]}'?)" if match else ""


def _nose(t: _Table) -> Nose:
    return Nose(
        shape=t.choice("shape", NOSE_SHAPES),
        length_m=t.number("length_m", 0.0, _MAX_LENGTH_M, lo_open=True),
        wall_thickness_m=t.number("wall_thickness_m", 0.0, _MAX_WALL_M, lo_open=True),
        density_kgm3=t.number("density_kgm3", 0.0, _MAX_DENSITY_KGM3, lo_open=True),
    )


def _body(t: _Table) -> Body:
    return Body(
        diameter_m=t.number("diameter_m", *_BODY_DIAMETER_RANGE_M),
        length_m=t.number("length_m", 0.0, _MAX_LENGTH_M, lo_open=True),
        wall_thickness_m=t.number("wall_thickness_m", 0.0, _MAX_WALL_M, lo_open=True),
        density_kgm3=t.number("density_kgm3", 0.0, _MAX_DENSITY_KGM3, lo_open=True),
        roughness_m=t.number("roughness_m", 0.0, _MAX_ROUGHNESS_M),
    )


def _fin_set(t: _Table, min_count: int, max_count: int) -> FinSet:
    return FinSet(
        count=t.integer("count", min_count, max_count),
        root_chord_m=t.number("root_chord_m", 0.0, _MAX_FIN_DIM_M, lo_open=True),
        tip_chord_m=t.number("tip_chord_m", 0.0, _MAX_FIN_DIM_M),
        span_m=t.number("span_m", 0.0, _MAX_FIN_DIM_M, lo_open=True),
        sweep_m=t.number("sweep_m", 0.0, _MAX_FIN_DIM_M),
        thickness_m=t.number("thickness_m", 0.0, _MAX_WALL_M, lo_open=True),
        x_root_le_m=t.number("x_root_le_m", 0.0, _MAX_LENGTH_M),
        density_kgm3=t.number("density_kgm3", 0.0, _MAX_DENSITY_KGM3, lo_open=True),
        leading_edge=t.choice("leading_edge", LEADING_EDGES),
    )


def _canards(t: _Table) -> Canards:
    return Canards(
        fins=_fin_set(t, CANARD_COUNT, CANARD_COUNT),
        max_deflection_deg=t.number("max_deflection_deg", 0.0, _MAX_DEFLECTION_DEG, lo_open=True),
        stall_deg=t.number("stall_deg", 0.0, _MAX_STALL_DEG, lo_open=True),
    )


_SHAPE_DIMENSIONS: dict[MassShape, tuple[str, ...]] = {
    "point": (),
    "cylinder": ("radius_m", "length_m"),
    "box": ("length_m", "width_m", "height_m"),
}


def _point_mass(t: _Table) -> PointMass:
    name = t.string("name")
    mass_kg = t.number("mass_kg", 0.0, _MAX_POINT_MASS_KG)
    x_m = t.number("x_m", 0.0, _MAX_LENGTH_M)
    shape = t.choice("shape", MASS_SHAPES)
    dims = {key: t.number(key, 0.0, _MAX_LENGTH_M, lo_open=True) for key in _SHAPE_DIMENSIONS[shape]}
    return PointMass(name=name, mass_kg=mass_kg, x_m=x_m, shape=shape, **dims)


def _mass_override(t: _Table) -> MassOverride:
    return MassOverride(
        dry_mass_kg=t.number("dry_mass_kg", 0.0, _MAX_DRY_MASS_KG, lo_open=True),
        dry_x_cg_m=t.number("dry_x_cg_m", 0.0, _MAX_LENGTH_M),
    )


def _launch(t: _Table) -> Launch:
    return Launch(
        rail_length_m=t.number("rail_length_m", 0.0, _MAX_RAIL_LENGTH_M, lo_open=True),
        site_altitude_m=t.number("site_altitude_m", *_SITE_ALTITUDE_RANGE_M),
    )


def _mission(t: _Table) -> Mission:
    return Mission(qbar_floor_pa=t.number("qbar_floor_pa", 0.0, _MAX_QBAR_FLOOR_PA, lo_open=True))


def _check_fin_extent(fins: FinSet, where: str, nose: Nose, length_m: float) -> None:
    if fins.x_root_le_m < nose.length_m:
        raise RocketFileError(
            f"{where}.x_root_le_m = {fins.x_root_le_m} is ahead of the body tube"
            f" (nose.length_m = {nose.length_m})"
        )
    end = fins.x_root_le_m + max(fins.root_chord_m, fins.sweep_m + fins.tip_chord_m)
    if end > length_m + _FLUSH_TOL_M:
        raise RocketFileError(
            f"{where} extends to {end:.6g} m (x_root_le_m + max(root_chord_m, sweep_m + tip_chord_m)),"
            f" past the aft end nose.length_m + body.length_m = {length_m} m"
        )


def _check_inside(value: float, what: str, length_m: float) -> None:
    if not 0.0 <= value <= length_m + _FLUSH_TOL_M:
        raise RocketFileError(
            f"{what} = {value} outside the rocket [0, {length_m}] m (nose.length_m + body.length_m)"
        )


def _check_geometry(rocket: Rocket) -> None:
    length = rocket.length_m
    _check_fin_extent(rocket.tail, "tail", rocket.nose, length)
    _check_fin_extent(rocket.canards.fins, "canards", rocket.nose, length)
    if rocket.canards.fins.x_root_le_m >= rocket.tail.x_root_le_m:
        raise RocketFileError(
            f"canards.x_root_le_m = {rocket.canards.fins.x_root_le_m} is not ahead of"
            f" tail.x_root_le_m = {rocket.tail.x_root_le_m}"
        )
    for i, pm in enumerate(rocket.masses):
        _check_inside(pm.x_m, f"mass[{i}].x_m", length)
    if rocket.mass_override is not None:
        _check_inside(rocket.mass_override.dry_x_cg_m, "mass_override.dry_x_cg_m", length)
    _check_inside(rocket.motor_x_aft_m, "motor.x_aft_m", length)


def check_motor_fit(rocket: Rocket, motor: Motor) -> None:
    """Raise RocketFileError unless the motor fits inside the body tube."""
    if motor.diameter_m >= rocket.body.diameter_m:
        raise RocketFileError(
            f"motor diameter {motor.diameter_m} m is not below body.diameter_m = {rocket.body.diameter_m} m"
        )
    front = rocket.motor_x_aft_m - motor.length_m
    if front < rocket.nose.length_m:
        raise RocketFileError(
            f"motor front end motor.x_aft_m - motor length = {front:.6g} m is ahead of the body tube"
            f" (nose.length_m = {rocket.nose.length_m})"
        )


def load_rocket(path: Path) -> Rocket:
    """Load and validate a rocket TOML file; raises RocketFileError on any problem."""
    path = Path(path)
    try:
        with path.open("rb") as f:
            data = tomllib.load(f)
    except OSError as e:
        raise RocketFileError(f"{path}: {e.strerror or e}") from e
    except (UnicodeDecodeError, tomllib.TOMLDecodeError) as e:
        raise RocketFileError(f"{path}: {e}") from e

    try:
        return _parse(data, path.parent)
    except RocketFileError as e:
        raise RocketFileError(f"{path}: {e}") from e


def _parse(data: dict[str, Any], directory: Path) -> Rocket:
    root = _Table(data, "")

    def parse[T](key: str, parser: Callable[[_Table], T]) -> T:
        table = _Table(root.raw(key), key)
        value = parser(table)
        table.finish()
        return value

    name = root.string("name")
    check_name(name, RocketFileError)
    nose = parse("nose", _nose)
    body = parse("body", _body)
    tail = parse("tail", lambda t: _fin_set(t, *_TAIL_COUNT_RANGE))
    canards = parse("canards", _canards)
    motor_file, motor_x_aft_m = parse(
        "motor", lambda t: (directory / t.string("file"), t.number("x_aft_m", 0.0, _MAX_LENGTH_M, lo_open=True))
    )
    if not motor_file.is_file():
        raise RocketFileError(f"motor.file: {motor_file} does not exist (paths are relative to the rocket file)")

    entries = root.raw("mass")
    if not isinstance(entries, list):
        raise RocketFileError("mass: expected an array of tables ([[mass]])")
    masses = []
    for i, entry in enumerate(entries):
        table = _Table(entry, f"mass[{i}]")
        masses.append(_point_mass(table))
        table.finish()

    mass_override = parse("mass_override", _mass_override) if "mass_override" in data else None
    launch = parse("launch", _launch)
    mission = parse("mission", _mission)
    root.finish()

    rocket = Rocket(
        name=name,
        nose=nose,
        body=body,
        tail=tail,
        canards=canards,
        motor_file=motor_file,
        motor_x_aft_m=motor_x_aft_m,
        masses=tuple(masses),
        mass_override=mass_override,
        launch=launch,
        mission=mission,
    )
    _check_geometry(rocket)
    return rocket
