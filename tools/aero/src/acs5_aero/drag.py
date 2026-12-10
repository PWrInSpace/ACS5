"""Zero-lift drag coefficient by component buildup (Niskanen 2009)."""

import functools
import math
from dataclasses import dataclass

import numpy as np

from acs5_aero.atmosphere import isa
from acs5_aero.barrowman import check_mach, fin_area_m2
from acs5_aero.mass import nose_profile
from acs5_aero.motor import Motor
from acs5_aero.rocket import FinSet, Nose, Rocket

_NOSE_SLICES = 200
_RE_LAMINAR_LIMIT = 1e4
_CF_LAMINAR = 1.48e-2
_MIN_REYNOLDS_MACH = 0.05


@dataclass(frozen=True)
class DragBreakdown:
    """Drag coefficients on rocket.ref_area_m2."""

    friction: float
    nose_pressure: float
    fin_pressure: float
    base: float

    @property
    def total(self) -> float:
        return self.friction + self.nose_pressure + self.fin_pressure + self.base


def friction_coefficient(reynolds: float, mach: float, roughness_m: float, length_m: float) -> float:
    """Compressible skin-friction coefficient, the larger of the smooth and roughness-limited values."""
    check_mach(mach)
    smooth = _CF_LAMINAR if reynolds < _RE_LAMINAR_LIMIT else 1 / (1.50 * math.log(reynolds) - 5.6) ** 2
    rough = 0.032 * math.pow(roughness_m / length_m, 0.2)
    # Each compressibility correction belongs to its own regime, so correct first, then take the max.
    return max(smooth * (1 - 0.1 * mach**2), rough / (1 + 0.18 * mach**2))


def _base_coefficient(mach: float) -> float:
    return 0.12 + 0.13 * mach**2


def nose_wetted_area_m2(rocket: Rocket) -> float:
    """Lateral surface area of the nose cone."""
    return _nose_wetted_area_m2(rocket.nose, rocket.body_radius_m)


# Trajectory integration calls drag() at every RK stage; the slice integral would dominate it.
@functools.lru_cache(maxsize=64)
def _nose_wetted_area_m2(nose: Nose, radius: float) -> float:
    x = np.linspace(0.0, nose.length_m, _NOSE_SLICES + 1)
    r = nose_profile(nose, radius, x)
    return float((math.pi * (r[:-1] + r[1:]) * np.hypot(np.diff(x), np.diff(r))).sum())


def _fin_friction_area_m2(fins: FinSet) -> float:
    mean_chord = (fins.root_chord_m + fins.tip_chord_m) / 2
    wetted = 2 * fin_area_m2(fins) * fins.count
    return (1 + 2 * fins.thickness_m / mean_chord) * wetted


def _fin_pressure_area_m2(fins: FinSet, mach: float) -> float:
    if fins.leading_edge == "rounded":
        leading = math.pow(1 - mach**2, -0.417) - 1
    else:
        leading = 0.85 * (1 + mach**2 / 4 + mach**4 / 40)
    cos2_sweep = 1 / (1 + (fins.sweep_m / fins.span_m) ** 2)
    frontal = fins.count * fins.thickness_m * fins.span_m
    return (leading * cos2_sweep + _base_coefficient(mach)) * frontal


def _nose_pressure(rocket: Rocket) -> float:
    if rocket.nose.shape != "cone":
        return 0.0
    radius = rocket.body_radius_m
    sin2_half_angle = radius**2 / (radius**2 + rocket.nose.length_m**2)
    return 0.8 * sin2_half_angle


def drag(rocket: Rocket, motor: Motor, mach: float, altitude_m: float, motor_on: bool) -> DragBreakdown:
    """Zero-lift drag breakdown at the given Mach number and ISA altitude."""
    check_mach(mach)
    air = isa(altitude_m)
    s_ref = rocket.ref_area_m2
    d = rocket.ref_diameter_m
    length = rocket.length_m
    # Below Mach 0.05 Re would fall into the laminar branch, whose Cf is several times the real value.
    reynolds = max(mach, _MIN_REYNOLDS_MACH) * air.speed_of_sound_ms * length / air.kinematic_viscosity_m2s
    cf = friction_coefficient(reynolds, mach, rocket.body.roughness_m, length)

    body_wetted = nose_wetted_area_m2(rocket) + math.pi * d * rocket.body.length_m
    fineness = length / d
    fin_sets = (rocket.tail, rocket.canards.fins)
    friction_area = (1 + 1 / (2 * fineness)) * body_wetted + sum(
        _fin_friction_area_m2(f) for f in fin_sets
    )
    friction = cf * friction_area / s_ref
    nose = _nose_pressure(rocket)
    fins = sum(_fin_pressure_area_m2(f, mach) for f in fin_sets) / s_ref

    base_area = s_ref
    if motor_on:
        # Nozzle exit area approximated by the motor's cross-section.
        base_area -= math.pi * motor.diameter_m**2 / 4
    base = _base_coefficient(mach) * base_area / s_ref

    return DragBreakdown(
        friction=friction,
        nose_pressure=nose,
        fin_pressure=fins,
        base=base,
    )
