import math

import numpy as np
import pytest

from acs5_aero import trajectory
from acs5_aero.atmosphere import G0_MS2, isa
from acs5_aero.drag import DragBreakdown
from acs5_aero.errors import AeroError
from acs5_aero.mass import mass_props
from acs5_aero.motor import Motor
from acs5_aero.rocket import Rocket
from acs5_aero.trajectory import Trajectory, fly


def constant_motor(thrust_n: float, burn_time_s: float) -> Motor:
    t = np.array([0.0, burn_time_s])
    f = np.array([thrust_n, thrust_n])
    return Motor(
        designation="synthetic",
        diameter_m=0.054,
        length_m=0.236,
        propellant_mass_kg=0.0,
        total_mass_kg=1.0,
        t_s=t,
        thrust_n=f,
    )


@pytest.fixture(scope="module")
def k360_flight(simple_rocket: Rocket, k360: Motor) -> tuple[Rocket, Motor, Trajectory]:
    return simple_rocket, k360, fly(simple_rocket, k360)


def test_vacuum_constant_thrust_matches_closed_form(simple_rocket: Rocket, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(trajectory, "drag", lambda *a, **k: DragBreakdown(0.0, 0.0, 0.0, 0.0))
    thrust_n, burn_s = 300.0, 2.0
    motor = constant_motor(thrust_n, burn_s)
    m = mass_props(simple_rocket, motor, 0.0).mass_kg
    v_bo = (thrust_n / m - G0_MS2) * burn_s
    apogee = 0.5 * (thrust_n / m - G0_MS2) * burn_s**2 + v_bo**2 / (2 * G0_MS2)

    tr = fly(simple_rocket, motor)

    site = simple_rocket.launch.site_altitude_m
    assert tr.speed_mps[tr.burnout_index] == pytest.approx(v_bo, rel=1e-3)
    assert tr.altitude_m[tr.apogee_index] - site == pytest.approx(apogee, rel=1e-3)


def test_k360_burnout_and_apogee(k360_flight: tuple[Rocket, Motor, Trajectory]) -> None:
    _, motor, tr = k360_flight
    dt = trajectory.DT_S
    assert tr.t_s[tr.burnout_index] == pytest.approx(motor.burn_time_s, abs=dt * 1.001)
    assert tr.t_s[int(np.argmax(tr.speed_mps))] == pytest.approx(motor.burn_time_s, abs=0.2)
    assert tr.altitude_m[tr.apogee_index] > tr.altitude_m[tr.burnout_index]
    assert tr.apogee_index == len(tr.t_s) - 1
    assert np.max(tr.mach) <= 0.8


def test_vertical_no_wind_air_angle_is_zero(k360_flight: tuple[Rocket, Motor, Trajectory]) -> None:
    _, _, tr = k360_flight
    assert np.all(tr.air_angle_from_vertical_deg == 0.0)


def test_tilt_and_headwind_air_angle_at_burnout_exceeds_tilt(simple_rocket: Rocket, k360: Motor) -> None:
    tr = fly(simple_rocket, k360, launch_tilt_deg=10.0, wind_mps=10.0)
    assert tr.air_angle_from_vertical_deg[tr.burnout_index] > 10.0


def test_arrays_are_read_only(k360_flight: tuple[Rocket, Motor, Trajectory]) -> None:
    _, _, tr = k360_flight
    angle = tr.air_angle_from_vertical_deg
    for a in (tr.t_s, tr.altitude_m, tr.speed_mps, tr.mach, tr.qbar_pa, angle):
        assert len(a) == len(tr.t_s)
        with pytest.raises(ValueError):
            a[0] = 1.0


def test_qbar_consistent_with_mach(k360_flight: tuple[Rocket, Motor, Trajectory]) -> None:
    _, _, tr = k360_flight
    i = tr.burnout_index
    assert tr.qbar_pa[0] == 0.0
    assert tr.qbar_pa[i] > 0.0
    assert tr.speed_mps[i] == pytest.approx(tr.mach[i] * isa(tr.altitude_m[i]).speed_of_sound_mps, rel=1e-12)


def test_excessive_thrust_stops_at_mach_limit(simple_rocket: Rocket) -> None:
    tr = fly(simple_rocket, constant_motor(5000.0, 3.0))
    assert tr.failure is not None and "Mach 0.8" in tr.failure
    assert np.all(tr.mach <= 0.8)


def test_motor_too_weak_to_leave_rail_fails(simple_rocket: Rocket) -> None:
    tr = fly(simple_rocket, constant_motor(10.0, 2.0))
    assert tr.failure is not None and "rail" in tr.failure
    assert tr.rail_exit_index == -1


def test_tilted_rail_exit_is_along_the_rail(simple_rocket: Rocket, k360: Motor) -> None:
    tr = fly(simple_rocket, k360, launch_tilt_deg=10.0)
    rail_length = simple_rocket.launch.rail_length_m
    along_rail = (tr.altitude_m - simple_rocket.launch.site_altitude_m) / math.cos(math.radians(10.0))
    on_rail = along_rail < rail_length
    first_off = int(np.argmin(on_rail))
    assert tr.rail_exit_index == first_off
    assert np.all(on_rail[:first_off]) and not np.any(on_rail[first_off:])
    assert np.all(tr.air_angle_from_vertical_deg[:first_off] == 10.0)
    assert along_rail[first_off] == pytest.approx(rail_length, abs=0.2)
    assert tr.air_angle_from_vertical_deg[first_off] == pytest.approx(10.0, abs=0.5)


def test_mass_matches_mass_props(simple_rocket: Rocket, k360: Motor) -> None:
    motor = k360
    flight = trajectory._Flight(simple_rocket, motor, 0.0, 0.0)
    for t in np.linspace(0.0, motor.burn_time_s, 15):
        assert flight.mass_kg(t) == pytest.approx(mass_props(simple_rocket, motor, t).mass_kg, rel=1e-12)


def test_negative_wind_is_rejected(simple_rocket: Rocket, k360: Motor) -> None:
    with pytest.raises(AeroError, match="wind"):
        fly(simple_rocket, k360, wind_mps=-1.0)
