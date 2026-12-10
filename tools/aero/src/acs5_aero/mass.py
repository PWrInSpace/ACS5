"""Mass, centre of gravity and moments of inertia of the rocket."""

import functools
import math
from collections.abc import Iterable
from dataclasses import dataclass
from typing import assert_never

import numpy as np
from numpy.typing import NDArray

from acs5_aero.errors import AeroError
from acs5_aero.motor import Motor
from acs5_aero.rocket import FinSet, Nose, PointMass, Rocket

NOSE_SLICES = 200
# Fin integrands over the span (mass moments, roll-damping strips) are cubic, so three Gauss-Legendre nodes are exact.
_NODES, _WEIGHTS = np.polynomial.legendre.leggauss(3)
SPAN_ETA, SPAN_ETA_WEIGHTS = (_NODES + 1) / 2, _WEIGHTS / 2


@dataclass(frozen=True)
class MassProps:
    """Mass properties; inertia about axes through the CG, Izz = Iyy."""

    mass_kg: float
    x_cg_m: float
    ixx_kgm2: float
    iyy_kgm2: float


@dataclass(frozen=True)
class _Part:
    mass_kg: float
    x_m: float
    ixx_kgm2: float
    iyy_own_kgm2: float  # about a transverse axis through the part's own CG


def _combine(parts: Iterable[_Part]) -> MassProps:
    parts = list(parts)
    m = sum(p.mass_kg for p in parts)
    if not m > 0.0:
        raise AeroError(f"total mass {m} kg is not positive")
    x = sum(p.mass_kg * p.x_m for p in parts) / m
    return MassProps(
        mass_kg=m,
        x_cg_m=x,
        ixx_kgm2=sum(p.ixx_kgm2 for p in parts),
        iyy_kgm2=sum(p.iyy_own_kgm2 + p.mass_kg * (p.x_m - x) ** 2 for p in parts),
    )


def _solid_cylinder(m: float, x: float, radius: float, length: float) -> _Part:
    return _Part(m, x, m * radius**2 / 2, m * (3 * radius**2 + length**2) / 12)


def nose_profile(nose: Nose, radius: float, x: NDArray[np.float64]) -> NDArray[np.float64]:
    """Outer radius of the nose at axial positions x from its tip."""
    length = nose.length_m
    if nose.shape == "cone":
        return radius * x / length
    if nose.shape == "ogive":
        rho = (radius**2 + length**2) / (2 * radius)
        return np.maximum(np.sqrt(rho**2 - (length - x) ** 2) + radius - rho, 0.0)
    if nose.shape == "vonkarman":
        theta = np.arccos(np.clip(1 - 2 * x / length, -1.0, 1.0))
        return radius * np.sqrt((theta - np.sin(2 * theta) / 2) / math.pi)
    assert_never(nose.shape)


def _nose_part(nose: Nose, radius: float) -> _Part:
    x = np.linspace(0.0, nose.length_m, NOSE_SLICES + 1)
    # Shell sits at mid-wall radius, matching the body tube whose mass is 2*pi*r_mid*t per length.
    r = np.maximum(nose_profile(nose, radius, x) - nose.wall_thickness_m / 2, 0.0)
    r1, r2, dx = r[:-1], r[1:], np.diff(x)
    # Each slice is a thin-walled frustum: lateral area, area centroid, mean r^2 of a linear profile.
    dm = nose.density_kgm3 * nose.wall_thickness_m * math.pi * (r1 + r2) * np.hypot(dx, r2 - r1)
    sum_r = np.where(r1 + r2 > 0.0, r1 + r2, 1.0)
    xc = x[:-1] + dx * (r1 + 2 * r2) / (3 * sum_r)
    r_sq = (r1**2 + r2**2) / 2
    m = float(dm.sum())
    if m == 0.0:
        return _Part(0.0, 0.0, 0.0, 0.0)
    x_cg = float((dm * xc).sum()) / m
    iyy = float((dm * (r_sq / 2 + (xc - x_cg) ** 2)).sum())
    return _Part(m, x_cg, float((dm * r_sq).sum()), iyy)


def _body_part(rocket: Rocket) -> _Part:
    b = rocket.body
    ro = rocket.body_radius_m
    ri = ro - b.wall_thickness_m
    m = b.density_kgm3 * math.pi * (ro**2 - ri**2) * b.length_m
    x = rocket.nose.length_m + b.length_m / 2
    return _Part(m, x, m * (ro**2 + ri**2) / 2, m * (3 * (ro**2 + ri**2) + b.length_m**2) / 12)


def _fin_set_part(fins: FinSet, body_radius: float) -> _Part:
    s, cr, ct = fins.span_m, fins.root_chord_m, fins.tip_chord_m
    y = s * SPAN_ETA
    w = s * SPAN_ETA_WEIGHTS
    chord = cr + (ct - cr) * y / s
    x_mid = fins.x_root_le_m + fins.sweep_m * y / s + chord / 2
    dm = fins.density_kgm3 * fins.thickness_m * chord * w
    m = float(dm.sum())
    if m == 0.0:
        return _Part(0.0, 0.0, 0.0, 0.0)
    x_cg = float((dm * x_mid).sum()) / m
    i_axial = float((dm * ((x_mid - x_cg) ** 2 + chord**2 / 12)).sum())
    i_radial = float((dm * (body_radius + y) ** 2).sum())
    n = fins.count
    # For three or more equally spaced fins the sum of sin^2 of their roll angles is n/2.
    return _Part(n * m, x_cg, n * i_radial, n * i_axial + n * i_radial / 2)


def _point_mass_part(pm: PointMass) -> _Part:
    m = pm.mass_kg
    if pm.shape == "cylinder":
        return _solid_cylinder(m, pm.x_m, pm.radius_m, pm.length_m)
    if pm.shape == "box":
        ixx = m * (pm.width_m**2 + pm.height_m**2) / 12
        # Iyy and Izz of a box differ; the model keeps one transverse inertia, so use their mean.
        iyy = m * (pm.length_m**2 + (pm.width_m**2 + pm.height_m**2) / 2) / 12
        return _Part(m, pm.x_m, ixx, iyy)
    if pm.shape == "point":
        return _Part(m, pm.x_m, 0.0, 0.0)
    assert_never(pm.shape)


def _computed_dry(rocket: Rocket) -> MassProps:
    radius = rocket.body_radius_m
    parts = [
        _nose_part(rocket.nose, radius),
        _body_part(rocket),
        _fin_set_part(rocket.tail, radius),
        _fin_set_part(rocket.canards.fins, radius),
        *(_point_mass_part(pm) for pm in rocket.masses),
    ]
    return _combine(parts)


# Trajectory and checks query the mass at every step; the dry part never changes.
@functools.lru_cache(maxsize=16)
def dry_mass_props(rocket: Rocket) -> MassProps:
    """Mass properties without the motor, with the rocket's mass override applied."""
    computed = _computed_dry(rocket)
    override = rocket.mass_override
    if override is None:
        return computed
    m, x = override.dry_mass_kg, override.dry_x_cg_m
    k = m / computed.mass_kg
    return MassProps(
        mass_kg=m,
        x_cg_m=x,
        ixx_kgm2=k * computed.ixx_kgm2,
        # A rigid shift to the measured CG leaves inertia about the CG unchanged; no parallel-axis term.
        iyy_kgm2=k * computed.iyy_kgm2,
    )


def mass_props(rocket: Rocket, motor: Motor, t: float) -> MassProps:
    """Mass properties of the rocket with the motor at time t [s]."""
    dry = dry_mass_props(rocket)
    x_motor = rocket.motor_x_aft_m - motor.length_m / 2
    r, length = motor.diameter_m / 2, motor.length_m
    return _combine(
        [
            _Part(dry.mass_kg, dry.x_cg_m, dry.ixx_kgm2, dry.iyy_kgm2),
            _solid_cylinder(motor.total_mass_kg - motor.propellant_mass_kg, x_motor, r, length),
            _solid_cylinder(motor.propellant_mass(t), x_motor, r, length),
        ]
    )
