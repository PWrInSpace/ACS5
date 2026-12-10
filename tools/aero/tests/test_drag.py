import itertools
import math
from dataclasses import replace

import numpy as np
import pytest

from acs5_aero.atmosphere import isa
from acs5_aero.drag import drag, friction_coefficient, nose_wetted_area_m2
from acs5_aero.errors import MachOutOfRange
from acs5_aero.motor import Motor
from acs5_aero.rocket import Rocket

# minimal.toml: body d = 0.098 m, so S_ref = pi * 0.049^2.
S_REF = math.pi * 0.049**2



def test_friction_smooth_at_re_1e6() -> None:
    expected = 1 / (1.50 * math.log(1e6) - 5.6) ** 2  # 4.372e-3
    assert friction_coefficient(1e6, 0.0, roughness_m=0.0, length_m=1.8) == pytest.approx(expected)
    assert friction_coefficient(1e6, 0.5, roughness_m=0.0, length_m=1.8) == pytest.approx(
        expected * (1 - 0.1 * 0.25)
    )


def test_friction_low_reynolds_is_constant() -> None:
    assert friction_coefficient(5e3, 0.0, roughness_m=0.0, length_m=1.8) == pytest.approx(1.48e-2)


def test_friction_rough_surface_uses_roughness_limit() -> None:
    rough = 0.032 * (1e-3 / 1.8) ** 0.2  # 7.147e-3, above the smooth 4.372e-3
    assert friction_coefficient(1e6, 0.0, roughness_m=1e-3, length_m=1.8) == pytest.approx(rough)
    assert friction_coefficient(1e6, 0.5, roughness_m=1e-3, length_m=1.8) == pytest.approx(
        rough / (1 + 0.18 * 0.25)
    )


def test_base_drag_at_rest(simple_rocket: Rocket, k360: Motor) -> None:
    off = drag(simple_rocket, k360, 0.0, 0.0, motor_on=False)
    on = drag(simple_rocket, k360, 0.0, 0.0, motor_on=True)
    assert off.base == pytest.approx(0.12)
    # nozzle exit taken as the 54 mm motor diameter
    assert on.base == pytest.approx(0.12 * (1 - (0.054 / 0.098) ** 2))


def test_base_drag_grows_with_mach(simple_rocket: Rocket, k360: Motor) -> None:
    assert drag(simple_rocket, k360, 0.5, 0.0, motor_on=False).base == pytest.approx(0.12 + 0.13 * 0.25)


def test_rounded_fin_pressure_at_rest_is_trailing_edge_only(simple_rocket: Rocket, k360: Motor) -> None:
    # four tail fins 3 mm x 0.10 m and four canards 3 mm x 0.05 m
    frontal = 4 * 0.003 * 0.10 + 4 * 0.003 * 0.05
    d = drag(simple_rocket, k360, 0.0, 0.0, motor_on=False)
    assert d.fin_pressure == pytest.approx(0.12 * frontal / S_REF)


def test_square_fin_pressure_at_rest(simple_rocket: Rocket, k360: Motor) -> None:
    rocket = replace(
        simple_rocket,
        tail=replace(simple_rocket.tail, leading_edge="square"),
        canards=replace(
            simple_rocket.canards,
            fins=replace(simple_rocket.canards.fins, leading_edge="square"),
        ),
    )
    # cos^2 of leading-edge sweep: tail tan = 0.08/0.10, canards tan = 0.02/0.05
    leading = 0.85 * (4 * 0.003 * 0.10 / (1 + 0.8**2) + 4 * 0.003 * 0.05 / (1 + 0.4**2))
    trailing = 0.12 * (4 * 0.003 * 0.10 + 4 * 0.003 * 0.05)
    d = drag(rocket, k360, 0.0, 0.0, motor_on=False)
    assert d.fin_pressure == pytest.approx((leading + trailing) / S_REF)


def test_nose_pressure(simple_rocket: Rocket, k360: Motor) -> None:
    assert drag(simple_rocket, k360, 0.5, 0.0, motor_on=False).nose_pressure == 0.0
    cone = replace(simple_rocket, nose=replace(simple_rocket.nose, shape="cone"))
    # half-angle of a 0.30 m cone on radius 0.049 m: sin^2 = R^2 / (R^2 + L^2)
    expected = 0.8 * 0.049**2 / (0.049**2 + 0.30**2)  # 0.02079
    assert drag(cone, k360, 0.5, 0.0, motor_on=False).nose_pressure == pytest.approx(expected)


def test_total_is_sum_of_components(simple_rocket: Rocket, k360: Motor) -> None:
    d = drag(simple_rocket, k360, 0.6, 1000.0, motor_on=True)
    assert d.total == pytest.approx(d.friction + d.nose_pressure + d.fin_pressure + d.base, rel=1e-12)


def test_total_rises_with_mach(simple_rocket: Rocket, k360: Motor) -> None:
    totals = [drag(simple_rocket, k360, m, 0.0, motor_on=False).total for m in np.linspace(0.3, 0.8, 11)]
    assert all(b > a for a, b in itertools.pairwise(totals))


def test_mach_above_limit_rejected(simple_rocket: Rocket, k360: Motor) -> None:
    with pytest.raises(MachOutOfRange):
        drag(simple_rocket, k360, 0.85, 0.0, motor_on=False)


def test_simple_rocket_total_in_typical_range(simple_rocket: Rocket, k360: Motor) -> None:
    assert 0.3 < drag(simple_rocket, k360, 0.3, 0.0, motor_on=False).total < 0.7


def test_cone_nose_wetted_area(simple_rocket: Rocket) -> None:
    cone = replace(simple_rocket, nose=replace(simple_rocket.nose, shape="cone"))
    assert nose_wetted_area_m2(cone) == pytest.approx(math.pi * 0.049 * math.hypot(0.049, 0.30), rel=1e-9)


def _ogive_lateral_area(radius: float, length: float) -> float:
    rho = (radius**2 + length**2) / (2 * radius)
    x = np.linspace(0.0, length, 1_000_001)
    r = np.sqrt(rho**2 - (length - x) ** 2) + radius - rho
    return float((math.pi * (r[:-1] + r[1:]) * np.hypot(np.diff(x), np.diff(r))).sum())


def test_friction_hand_assembled(simple_rocket: Rocket, k360: Motor) -> None:
    air = isa(0.0)
    length, d = 0.30 + 1.50, 0.098
    re = 0.3 * air.speed_of_sound_ms * length / air.kinematic_viscosity_m2s
    smooth = 1 / (1.50 * math.log(re) - 5.6) ** 2 * (1 - 0.1 * 0.3**2)
    rough = 0.032 * (2.0e-6 / length) ** 0.2 / (1 + 0.18 * 0.3**2)
    cf = max(smooth, rough)
    body_wetted = _ogive_lateral_area(0.049, 0.30) + math.pi * d * 1.50
    # both sides of four trapezoidal fins per set
    tail_wetted = 2 * 4 * (0.15 + 0.06) / 2 * 0.10
    canard_wetted = 2 * 4 * (0.06 + 0.04) / 2 * 0.05
    area = (
        (1 + 1 / (2 * length / d)) * body_wetted
        + (1 + 2 * 0.003 / 0.105) * tail_wetted
        + (1 + 2 * 0.003 / 0.05) * canard_wetted
    )
    expected = cf * area / S_REF
    assert expected == pytest.approx(0.2384692, rel=1e-4)
    assert drag(simple_rocket, k360, 0.3, 0.0, motor_on=False).friction == pytest.approx(expected, rel=1e-4)

