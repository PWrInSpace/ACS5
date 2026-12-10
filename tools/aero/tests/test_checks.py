import math
from dataclasses import replace

import pytest
from conftest import G

from acs5_aero import checks
from acs5_aero.barrowman import canard_trim_alpha_deg
from acs5_aero.checks import (
    BurnoutState,
    CheckReport,
    TurnResult,
    run_checks,
    turn_to_vertical,
)
from acs5_aero.drag import DragBreakdown
from acs5_aero.mass import mass_props
from acs5_aero.motor import Motor
from acs5_aero.rocket import Rocket
from acs5_aero.trajectory import Trajectory, fly


@pytest.fixture(scope="module")
def motor(k360: Motor) -> Motor:
    return k360


@pytest.fixture(scope="module")
def base_rocket(simple_rocket: Rocket) -> Rocket:
    return replace(simple_rocket, tail=replace(simple_rocket.tail, span_m=0.12))


@pytest.fixture(scope="module")
def base_flights(base_rocket: Rocket, motor: Motor) -> dict[float, Trajectory]:
    return {0.0: fly(base_rocket, motor), checks.WORST_TILT_DEG: fly(base_rocket, motor, 10.0, 10.0)}


@pytest.fixture
def cached_fly(base_flights: dict[float, Trajectory], monkeypatch: pytest.MonkeyPatch) -> None:
    """Make run_checks reuse the base rocket's flights."""
    # Variants change fin drag and mass only; the asserted failures do not depend on the flight.
    monkeypatch.setattr(checks, "fly", lambda rocket, motor, tilt=0.0, wind=0.0: base_flights[tilt])


def _trim_deg(rocket: Rocket, motor: Motor, mach: float) -> float:
    x_cg = mass_props(rocket, motor, motor.burn_time_s).x_cg_m
    return canard_trim_alpha_deg(rocket, x_cg, mach)


def _has_failure(report: CheckReport, word: str) -> bool:
    return any(word in f for f in report.failures)


def test_base_rocket_passes(base_rocket: Rocket, motor: Motor, cached_fly: None) -> None:
    assert run_checks(base_rocket, motor).failures == ()


def test_max_mach_covers_worst_case_flight(
    base_rocket: Rocket, motor: Motor, base_flights: dict[float, Trajectory], cached_fly: None
) -> None:
    worst = float(base_flights[checks.WORST_TILT_DEG].mach.max())
    assert worst > float(base_flights[0.0].mach.max())
    assert run_checks(base_rocket, motor).max_mach == worst


def test_small_tail_fails_margin(base_rocket: Rocket, motor: Motor, cached_fly: None) -> None:
    tail = replace(base_rocket.tail, span_m=0.08)
    report = run_checks(replace(base_rocket, tail=tail), motor)
    assert 0.0 < report.min_margin_cal < checks.MIN_MARGIN_CAL
    assert report.failures == (f"static margin {report.min_margin_cal:.2f} cal below 1.5 cal",)


def test_small_canards_fail_vertical(base_rocket: Rocket, motor: Motor, cached_fly: None) -> None:
    fins = replace(base_rocket.canards.fins, span_m=0.01, root_chord_m=0.02, tip_chord_m=0.01, sweep_m=0.0)
    rocket = replace(base_rocket, canards=replace(base_rocket.canards, fins=fins))
    report = run_checks(rocket, motor)
    assert math.isnan(report.time_to_vertical_s)
    assert report.body_angle_at_window_end_deg > 0.0
    assert _has_failure(report, "vertical")
    assert not _has_failure(report, "margin")


def test_high_qbar_floor_fails_coast(base_rocket: Rocket, motor: Motor, cached_fly: None) -> None:
    rocket = replace(base_rocket, mission=replace(base_rocket.mission, qbar_floor_pa=50000.0))
    report = run_checks(rocket, motor)
    assert report.coast_above_floor_s < checks.MIN_COAST_S
    assert _has_failure(report, "coast")


def test_unstable_rocket_reports_instead_of_raising(
    base_rocket: Rocket, motor: Motor, cached_fly: None
) -> None:
    tail = replace(base_rocket.tail, span_m=0.02)
    report = run_checks(replace(base_rocket, tail=tail), motor)
    assert report.min_margin_cal < 0.0
    assert math.isnan(report.canard_trim_deg) and math.isnan(report.time_to_vertical_s)
    assert _has_failure(report, "canard trim undefined: rocket is not statically stable")
    assert _has_failure(report, "turn to vertical undefined: rocket is not statically stable")


def test_coast_ends_at_apogee_when_qbar_stays_above_floor(
    base_rocket: Rocket, motor: Motor, base_flights: dict[float, Trajectory], cached_fly: None,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(checks, "turn_to_vertical", lambda *a: TurnResult(1.0, 0.0, 10.0))
    rocket = replace(base_rocket, mission=replace(base_rocket.mission, qbar_floor_pa=0.0))
    flight = base_flights[0.0]
    expected = flight.t_s[flight.apogee_index] - flight.t_s[flight.burnout_index]
    assert run_checks(rocket, motor).coast_above_floor_s == pytest.approx(expected)


def test_turn_from_vertical_takes_no_time(base_rocket: Rocket, motor: Motor) -> None:
    result = turn_to_vertical(base_rocket, motor, BurnoutState(200.0, 0.0, 500.0))
    assert result.time_to_vertical_s == 0.0
    assert result.window_s > 0.0


def test_turn_within_trim_takes_no_time(base_rocket: Rocket, motor: Motor) -> None:
    state = BurnoutState(200.0, 0.5 * _trim_deg(base_rocket, motor, 200.0 / 338.4), 500.0)
    assert turn_to_vertical(base_rocket, motor, state).time_to_vertical_s == 0.0


def test_ineffective_canards_let_gravity_turn_the_path(base_rocket: Rocket, motor: Motor) -> None:
    rocket = replace(base_rocket, canards=replace(base_rocket.canards, stall_deg=1e-6))
    result = turn_to_vertical(rocket, motor, BurnoutState(200.0, 10.0, 500.0))
    assert math.isnan(result.time_to_vertical_s)
    assert result.body_angle_at_window_end_deg > 10.0


def test_turn_without_drag_or_lift_is_ballistic(
    base_rocket: Rocket, motor: Motor, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(checks, "drag", lambda *a, **k: DragBreakdown(0.0, 0.0, 0.0, 0.0))
    rocket = replace(base_rocket, canards=replace(base_rocket.canards, stall_deg=1e-9))
    v0, gamma0 = 200.0, math.radians(10.0)
    result = turn_to_vertical(rocket, motor, BurnoutState(v0, math.degrees(gamma0), 500.0))
    # Horizontal air speed of 35 m/s keeps qbar above the floor, so the window closes at apogee.
    assert result.window_s == pytest.approx(v0 * math.cos(gamma0) / G, abs=0.01)
    assert result.body_angle_at_window_end_deg == pytest.approx(90.0, abs=0.1)

