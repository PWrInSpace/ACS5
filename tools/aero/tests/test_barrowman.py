import math
from collections.abc import Callable
from dataclasses import replace

import pytest

from acs5_aero.barrowman import (
    canard_trim_alpha_deg,
    fin_cp_x,
    fin_set_normal,
    fin_single_cna,
    nose_normal,
    static_margin_cal,
    total_normal,
)
from acs5_aero.errors import AeroError, MachOutOfRange
from acs5_aero.rocket import FinSet, NoseShape, Rocket


def _rect_fin(span: float, chord: float, x_le: float, count: int = 4) -> FinSet:
    return FinSet(
        count=count,
        root_chord_m=chord,
        tip_chord_m=chord,
        span_m=span,
        sweep_m=0.0,
        thickness_m=0.003,
        x_root_le_m=x_le,
        density_kgm3=1850.0,
        leading_edge="rounded",
    )


@pytest.fixture
def rect_rocket(simple_rocket: Rocket) -> Rocket:
    """Cone nose 0.3 m, body d 0.1 m, rectangular tail s = c = 0.1 m, canards s = c = 0.05 m."""
    return replace(
        simple_rocket,
        nose=replace(simple_rocket.nose, shape="cone", length_m=0.3),
        body=replace(simple_rocket.body, diameter_m=0.1),
        tail=_rect_fin(0.1, 0.1, 1.7),
        canards=replace(
            simple_rocket.canards,
            fins=_rect_fin(0.05, 0.05, 0.4),
            max_deflection_deg=15.0,
            stall_deg=15.0,
        ),
    )


# Hand-derived values for rect_rocket. S_ref = pi * 0.05^2. Both fin sets have A = 2s^2/(s*c) = 2,
# Gamma_c = 0, so CNa_1 = 4*pi*(S_fin/S_ref) / (2 + sqrt(4 + 4*beta^2)).
S_REF = math.pi * 0.05**2


def _rect_single(s_fin: float, kt: float, mach: float) -> float:
    beta2 = 1.0 - mach**2
    return kt * 4.0 * math.pi * (s_fin / S_REF) / (2.0 + math.sqrt(4.0 + 4.0 * beta2))


def _tail_set(mach: float) -> float:
    return 2.0 * _rect_single(0.01, 1.0 + 0.05 / 0.15, mach)


def _canard_set(mach: float) -> float:
    return 2.0 * _rect_single(0.0025, 1.0 + 0.05 / 0.10, mach)


X_NOSE, X_TAIL, X_CANARD = 0.2, 1.725, 0.4125


def _total(mach: float) -> tuple[float, float]:
    t, c = _tail_set(mach), _canard_set(mach)
    cna = 2.0 + t + c
    return cna, (2.0 * X_NOSE + t * X_TAIL + c * X_CANARD) / cna


@pytest.mark.parametrize(
    ("shape", "factor"), [("cone", 2.0 / 3.0), ("ogive", 0.466), ("vonkarman", 0.5)]
)
def test_nose(simple_rocket: Rocket, shape: NoseShape, factor: float) -> None:
    rocket = replace(simple_rocket, nose=replace(simple_rocket.nose, shape=shape, length_m=0.3))
    c = nose_normal(rocket, 0.3)
    assert c.cna_per_rad == 2.0
    assert c.x_cp_m == pytest.approx(factor * 0.3, rel=1e-12)


def test_rect_fin_incompressible() -> None:
    fin = _rect_fin(0.1, 0.1, 1.0)
    # A = 2, beta = 1, S_fin/S_ref = 1, K_T(B) = 1 + 0.05/0.15.
    expected = (4.0 / 3.0) * 2.0 * math.pi * 2.0 / (2.0 + math.sqrt(8.0))
    assert fin_single_cna(fin, 0.05, 0.01, 0.0) == pytest.approx(expected, rel=1e-12)


def test_rect_fin_mach_06() -> None:
    fin = _rect_fin(0.1, 0.1, 1.0)
    # beta = 0.8: (beta*A)^2 = 2.56.
    expected = (4.0 / 3.0) * 2.0 * math.pi * 2.0 / (2.0 + math.sqrt(4.0 + 2.56))
    m06 = fin_single_cna(fin, 0.05, 0.01, 0.6)
    assert m06 == pytest.approx(expected, rel=1e-12)
    ratio = (2.0 + math.sqrt(8.0)) / (2.0 + math.sqrt(6.56))
    assert m06 / fin_single_cna(fin, 0.05, 0.01, 0.0) == pytest.approx(ratio, rel=1e-12)


def test_body_interference_span_equals_radius() -> None:
    fin = _rect_fin(0.1, 0.1, 1.0)
    isolated = 2.0 * math.pi * 2.0 / (2.0 + math.sqrt(8.0))
    assert fin_single_cna(fin, 0.1, 0.01, 0.0) / isolated == pytest.approx(1.5, rel=1e-12)


def test_swept_trapezoidal_fin() -> None:
    fin = FinSet(
        count=4,
        root_chord_m=0.15,
        tip_chord_m=0.06,
        span_m=0.10,
        sweep_m=0.08,
        thickness_m=0.003,
        x_root_le_m=1.65,
        density_kgm3=1850.0,
        leading_edge="rounded",
    )
    # S_fin = 0.0105, A = 0.02/0.0105, tan(Gamma_c) = (0.08 + 0.03 - 0.075)/0.1 = 0.35,
    # beta = 0.6 at M = 0.8, r = 0.049, K_T(B) = 1 + 0.049/0.149.
    a = 0.02 / 0.0105
    cos_gc = 1.0 / math.sqrt(1.0 + 0.35**2)
    s_ref = math.pi * 0.049**2
    denom = 2.0 + math.sqrt(4.0 + (0.6 * a / cos_gc) ** 2)
    isolated = 2.0 * math.pi * a * (0.0105 / s_ref) / denom
    expected = (1.0 + 0.049 / 0.149) * isolated
    assert fin_single_cna(fin, 0.049, s_ref, 0.8) == pytest.approx(expected, rel=1e-12)
    x_cp = 1.65 + 0.08 * (0.15 + 0.12) / (3 * 0.21) + (0.21 - 0.15 * 0.06 / 0.21) / 6
    assert fin_cp_x(fin) == pytest.approx(x_cp, rel=1e-12)


def test_rect_fin_cp_quarter_chord() -> None:
    assert fin_cp_x(_rect_fin(0.1, 0.12, 1.3)) == pytest.approx(1.3 + 0.12 / 4, rel=1e-12)


def test_fin_set_four_is_twice_single(rect_rocket: Rocket) -> None:
    c = fin_set_normal(rect_rocket.tail, rect_rocket, 0.5)
    single = fin_single_cna(rect_rocket.tail, 0.05, rect_rocket.ref_area_m2, 0.5)
    assert c.cna_per_rad == pytest.approx(2.0 * single, rel=1e-12)
    assert c.cna_per_rad == pytest.approx(_tail_set(0.5), rel=1e-12)
    assert c.x_cp_m == pytest.approx(X_TAIL, rel=1e-12)


def test_fin_set_three_is_one_and_half_single(rect_rocket: Rocket) -> None:
    fins = replace(rect_rocket.tail, count=3)
    c = fin_set_normal(fins, rect_rocket, 0.5)
    assert c.cna_per_rad == pytest.approx(0.75 * _tail_set(0.5), rel=1e-12)


def test_fin_set_six_has_fin_interference(rect_rocket: Rocket) -> None:
    fins = replace(rect_rocket.tail, count=6)
    c = fin_set_normal(fins, rect_rocket, 0.5)
    single = _rect_single(0.01, 1.0 + 0.05 / 0.15, 0.5)
    assert c.cna_per_rad == pytest.approx(3.0 * single * 0.913, rel=1e-12)


def test_total_normal(rect_rocket: Rocket) -> None:
    cna, x_cp = _total(0.4)
    c = total_normal(rect_rocket, 0.4)
    assert c.cna_per_rad == pytest.approx(cna, rel=1e-12)
    assert c.x_cp_m == pytest.approx(x_cp, rel=1e-12)


def test_mach_max_allowed_above_rejected(rect_rocket: Rocket) -> None:
    total_normal(rect_rocket, 0.8)
    with pytest.raises(MachOutOfRange, match=r"0\.81"):
        total_normal(rect_rocket, 0.81)


@pytest.mark.parametrize("mach", [-0.01, 0.81, math.nan, math.inf])
def test_every_mach_function_guards(rect_rocket: Rocket, mach: float) -> None:
    calls: list[Callable[[], object]] = [
        lambda: nose_normal(rect_rocket, mach),
        lambda: fin_single_cna(rect_rocket.tail, 0.05, S_REF, mach),
        lambda: fin_set_normal(rect_rocket.tail, rect_rocket, mach),
        lambda: total_normal(rect_rocket, mach),
        lambda: static_margin_cal(rect_rocket, 0.9, mach),
        lambda: canard_trim_alpha_deg(rect_rocket, 0.9, mach),
    ]
    for call in calls:
        with pytest.raises(MachOutOfRange):
            call()


def test_static_margin(rect_rocket: Rocket) -> None:
    _, x_cp = _total(0.3)
    assert static_margin_cal(rect_rocket, 0.9, 0.3) == pytest.approx((x_cp - 0.9) / 0.1, rel=1e-12)


def _trim_gain(x_cg: float, mach: float) -> float:
    """alpha/delta for the unsaturated canards: CNa_c (x_cg - x_c) / (CNa (x_cp - x_cg))."""
    cna, x_cp = _total(mach)
    return _canard_set(mach) * (x_cg - X_CANARD) / (cna * (x_cp - x_cg))


def test_trim_unsaturated(rect_rocket: Rocket) -> None:
    rocket = replace(rect_rocket, canards=replace(rect_rocket.canards, stall_deg=40.0))
    k = _trim_gain(0.9, 0.5)
    alpha = canard_trim_alpha_deg(rocket, 0.9, 0.5)
    assert alpha == pytest.approx(k * 15.0, rel=1e-12)
    assert 15.0 + alpha <= 40.0


def test_trim_stall_limited(rect_rocket: Rocket) -> None:
    rocket = replace(rect_rocket, canards=replace(rect_rocket.canards, stall_deg=16.0))
    k = _trim_gain(0.9, 0.5)
    alpha_lin = k * 15.0
    assert 15.0 + alpha_lin > 16.0
    alpha = canard_trim_alpha_deg(rocket, 0.9, 0.5)
    assert alpha < alpha_lin
    delta_eff = alpha / k
    assert delta_eff < 15.0
    assert alpha + delta_eff == pytest.approx(16.0, rel=1e-12)


def test_trim_rejects_unstable(rect_rocket: Rocket) -> None:
    _, x_cp = _total(0.5)
    with pytest.raises(AeroError, match="stable"):
        canard_trim_alpha_deg(rect_rocket, x_cp + 0.01, 0.5)


def test_trim_rejects_canards_aft_of_cg(rect_rocket: Rocket) -> None:
    with pytest.raises(AeroError, match="canard"):
        canard_trim_alpha_deg(rect_rocket, 0.3, 0.5)
