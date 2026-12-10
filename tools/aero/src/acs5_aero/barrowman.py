"""Normal-force slope and centre of pressure by the Barrowman method (Barrowman 1967)."""

import math
from dataclasses import dataclass

from acs5_aero.errors import DesignError, MachOutOfRange
from acs5_aero.rocket import FinSet, Rocket

# Barrowman's subsonic fin-lift model has no transonic terms; above Mach 0.8 it is not trusted.
MACH_MAX = 0.8

_NOSE_CNA = 2.0
# Fin-fin interference for more than four fins, Niskanen (2009); four or fewer need none.
_FIN_INTERFERENCE = {5: 0.948, 6: 0.913, 7: 0.854, 8: 0.81}
_NOSE_CP_FRACTION = {"cone": 2.0 / 3.0, "ogive": 0.466, "vonkarman": 0.5}


@dataclass(frozen=True)
class Component:
    """Normal-force slope per radian on rocket.ref_area_m2 and CP from the nose tip."""

    cna_per_rad: float
    x_cp_m: float


def check_mach(mach: float) -> None:
    """Raise MachOutOfRange unless 0 <= mach <= MACH_MAX."""
    if not (math.isfinite(mach) and 0.0 <= mach <= MACH_MAX):
        raise MachOutOfRange(f"Mach {mach} outside the supported range [0, {MACH_MAX}]")


def nose_normal(rocket: Rocket, mach: float) -> Component:
    """Normal-force slope and CP of the nose cone."""
    check_mach(mach)
    nose = rocket.nose
    return Component(_NOSE_CNA, _NOSE_CP_FRACTION[nose.shape] * nose.length_m)


def fin_area_m2(fins: FinSet) -> float:
    """Planform area of one trapezoidal fin."""
    return (fins.root_chord_m + fins.tip_chord_m) / 2 * fins.span_m


def fin_single_cna(fins: FinSet, body_radius_m: float, ref_area_m2: float, mach: float) -> float:
    """Normal-force slope per radian of one fin in its own plane, with body interference K_T(B)."""
    check_mach(mach)
    cr, ct, s = fins.root_chord_m, fins.tip_chord_m, fins.span_m
    area = fin_area_m2(fins)
    aspect = 2 * s**2 / area
    beta = math.sqrt(1 - mach**2)
    cos_midchord = math.cos(math.atan((fins.sweep_m + ct / 2 - cr / 2) / s))
    isolated = (
        2 * math.pi * aspect * (area / ref_area_m2)
        / (2 + math.sqrt(4 + (beta * aspect / cos_midchord) ** 2))
    )
    interference = 1 + body_radius_m / (s + body_radius_m)
    return interference * isolated


def fin_cp_x(fins: FinSet) -> float:
    """Axial CP position of a fin from the nose tip."""
    cr, ct, xt = fins.root_chord_m, fins.tip_chord_m, fins.sweep_m
    return (
        fins.x_root_le_m
        + xt * (cr + 2 * ct) / (3 * (cr + ct))
        + (cr + ct - cr * ct / (cr + ct)) / 6
    )


def fin_set_normal(fins: FinSet, rocket: Rocket, mach: float) -> Component:
    """Normal-force slope and CP of an equally spaced set of three to eight fins."""
    single = fin_single_cna(fins, rocket.body_radius_m, rocket.ref_area_m2, mach)
    interference = _FIN_INTERFERENCE.get(fins.count, 1.0)
    return Component(fins.count / 2 * single * interference, fin_cp_x(fins))


def total_normal(rocket: Rocket, mach: float) -> Component:
    """Normal-force slope and CP of nose, tail and canards together."""
    parts = (
        nose_normal(rocket, mach),
        fin_set_normal(rocket.tail, rocket, mach),
        fin_set_normal(rocket.canards.fins, rocket, mach),
    )
    cna = sum(p.cna_per_rad for p in parts)
    return Component(cna, sum(p.cna_per_rad * p.x_cp_m for p in parts) / cna)


def static_margin_cal(rocket: Rocket, x_cg_m: float, mach: float) -> float:
    """Static margin in calibres, canards included."""
    return (total_normal(rocket, mach).x_cp_m - x_cg_m) / rocket.ref_diameter_m


def canard_trim_alpha_deg(rocket: Rocket, x_cg_m: float, mach: float) -> float:
    """Angle of attack in degrees that full canard deflection holds, limited by canard stall."""
    total = total_normal(rocket, mach)
    canard = fin_set_normal(rocket.canards.fins, rocket, mach)
    if total.x_cp_m <= x_cg_m:
        raise DesignError(f"rocket is not statically stable: CP {total.x_cp_m} m, CG {x_cg_m} m")
    if canard.x_cp_m >= x_cg_m:
        raise DesignError(f"canard CP {canard.x_cp_m} m is not ahead of CG {x_cg_m} m")
    canard_moment = canard.cna_per_rad * (x_cg_m - canard.x_cp_m)
    gain = canard_moment / (total.cna_per_rad * (total.x_cp_m - x_cg_m))
    c = rocket.canards
    # Canard local angle is capped at stall: alpha = gain * min(delta_max, stall - alpha).
    return min(gain * c.max_deflection_deg, gain * c.stall_deg / (1 + gain))
