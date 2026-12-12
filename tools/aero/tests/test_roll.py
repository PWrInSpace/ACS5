from collections.abc import Callable
from dataclasses import replace

import pytest

from acs5_aero.barrowman import fin_single_cna
from acs5_aero.errors import MachOutOfRange
from acs5_aero.rocket import FinSet, Rocket
from acs5_aero.roll import fin_mac_radius_m, roll_damping, roll_forcing_per_fin

R = 0.05
D = 0.1


def _fin(root: float, tip: float, span: float, count: int = 4) -> FinSet:
    return FinSet(
        count=count,
        root_chord_m=root,
        tip_chord_m=tip,
        span_m=span,
        sweep_m=0.0,
        thickness_m=0.003,
        x_root_le_m=1.7,
        density_kgm3=1850.0,
        leading_edge="rounded",
    )


@pytest.fixture
def rocket(simple_rocket: Rocket) -> Rocket:
    """Body d = 0.1 m."""
    return replace(simple_rocket, body=replace(simple_rocket.body, diameter_m=D))


def _cna1(fins: FinSet, rocket: Rocket, mach: float) -> float:
    return fin_single_cna(fins, R, rocket.ref_area_m2, mach)


def test_mac_radius_rectangular_is_mid_span() -> None:
    assert fin_mac_radius_m(_fin(0.1, 0.1, 0.1), R) == pytest.approx(R + 0.05)


def test_mac_radius_tapered_is_area_centroid() -> None:
    # ybar = s (cr + 2 ct) / (3 (cr + ct)) = 0.1 * 0.27 / 0.63
    assert fin_mac_radius_m(_fin(0.15, 0.06, 0.1), R) == pytest.approx(R + 0.1 * 0.27 / 0.63)


@pytest.mark.parametrize("mach", [0.0, 0.5, 0.8])
def test_roll_forcing_is_fin_slope_times_arm_over_d(rocket: Rocket, mach: float) -> None:
    fins = _fin(0.15, 0.06, 0.1)
    arm = R + 0.1 * 0.27 / 0.63
    expected = _cna1(fins, rocket, mach) * arm / D
    assert roll_forcing_per_fin(fins, rocket, mach) == pytest.approx(expected, rel=1e-12)


@pytest.mark.parametrize("mach", [0.0, 0.5, 0.8])
def test_roll_damping_rectangular_closed_form(rocket: Rocket, mach: float) -> None:
    c, s, n = 0.1, 0.1, 4
    fins = _fin(c, c, s, n)
    s_fin = c * s
    expected = -n * (_cna1(fins, rocket, mach) / s_fin) * c * ((R + s) ** 3 - R**3) / (3 * D**2)
    got = roll_damping(fins, rocket, mach)
    assert got < 0
    assert got == pytest.approx(expected, rel=1e-12)


def test_roll_damping_tapered_closed_form(rocket: Rocket) -> None:
    cr, ct, s = 0.15, 0.06, 0.1
    fins = _fin(cr, ct, s)
    tip = R + s
    k = (ct - cr) / s
    # c(xi) = cr + k (xi - r) integrated against xi^2 from r to r + s.
    integral = cr * (tip**3 - R**3) / 3 + k * ((tip**4 - R**4) / 4 - R * (tip**3 - R**3) / 3)
    s_fin = (cr + ct) / 2 * s
    expected = -4 * (_cna1(fins, rocket, 0.3) / s_fin) * integral / D**2
    assert roll_damping(fins, rocket, 0.3) == pytest.approx(expected, rel=1e-12)


def test_roll_damping_scales_with_fin_count(rocket: Rocket) -> None:
    three = roll_damping(_fin(0.15, 0.06, 0.1, 3), rocket, 0.5)
    six = roll_damping(_fin(0.15, 0.06, 0.1, 6), rocket, 0.5)
    assert six == pytest.approx(2 * three, rel=1e-12)


@pytest.mark.parametrize("func", [roll_forcing_per_fin, roll_damping])
def test_mach_above_limit_raises(rocket: Rocket, func: Callable[[FinSet, Rocket, float], float]) -> None:
    with pytest.raises(MachOutOfRange):
        func(_fin(0.1, 0.1, 0.1), rocket, 0.81)
