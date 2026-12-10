"""Roll forcing from fin deflection and roll damping from fin strips (Niskanen 2009)."""

import numpy as np

from acs5_aero.barrowman import fin_area_m2, fin_single_cna
from acs5_aero.rocket import FinSet, Rocket

# The strip integrand chord(eta) * radius(eta)^2 is cubic in span, so three Gauss nodes are exact.
_NODES, _WEIGHTS = np.polynomial.legendre.leggauss(3)
_ETA, _ETA_WEIGHTS = (_NODES + 1) / 2, _WEIGHTS / 2


def fin_mac_radius_m(fins: FinSet, body_radius_m: float) -> float:
    """Distance from the rocket axis to the spanwise centroid of one fin's area."""
    cr, ct, s = fins.root_chord_m, fins.tip_chord_m, fins.span_m
    return body_radius_m + s * (cr + 2 * ct) / (3 * (cr + ct))


def roll_forcing_per_fin(fins: FinSet, rocket: Rocket, mach: float) -> float:
    """Roll moment coefficient per radian of one fin's deflection; L = q S_ref d C_l delta, same sign as delta."""
    r = rocket.body_radius_m
    cna1 = fin_single_cna(fins, r, rocket.ref_area_m2, mach)
    return cna1 * fin_mac_radius_m(fins, r) / rocket.ref_diameter_m


def roll_damping(fins: FinSet, rocket: Rocket, mach: float) -> float:
    """Roll damping C_lp of the whole fin set; L = q S_ref d C_lp (p d / V), negative."""
    r = rocket.body_radius_m
    cna1 = fin_single_cna(fins, r, rocket.ref_area_m2, mach)
    cr, ct, s = fins.root_chord_m, fins.tip_chord_m, fins.span_m
    integral = s * float(np.sum(_ETA_WEIGHTS * (cr + (ct - cr) * _ETA) * (r + _ETA * s) ** 2))
    d = rocket.ref_diameter_m
    # Strip slope is finite-span CNa1*S_ref/S_fin with K_T(B), not 2D 2*pi/beta: conservative |C_lp|.
    return -fins.count * (cna1 / fin_area_m2(fins)) * integral / d**2
