"""Point-mass trajectory in the vertical plane from launch to apogee."""

import functools
import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np
from numpy.typing import NDArray

from acs5_aero.atmosphere import G0_MS2, mach_qbar
from acs5_aero.barrowman import MACH_MAX
from acs5_aero.drag import drag
from acs5_aero.errors import AeroError, MachOutOfRange
from acs5_aero.mass import mass_props
from acs5_aero.motor import Motor
from acs5_aero.rocket import Rocket

MAX_FLIGHT_TIME_S = 300.0
# Rail exit falls on a step boundary; at 5 ms that shifts the worst-case burnout angle by 0.3 deg.
DT_S = 0.002

Vector = NDArray[np.float64]


def rk4_step(f: Callable[[float, Vector], Vector], t: float, s: Vector, h: float) -> Vector:
    """One classical Runge-Kutta step of ds/dt = f(t, s)."""
    k1 = f(t, s)
    k2 = f(t + h / 2, s + h / 2 * k1)
    k3 = f(t + h / 2, s + h / 2 * k2)
    k4 = f(t + h, s + h * k3)
    return s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def _frozen(values: list[float]) -> Vector:
    a = np.array(values)
    a.flags.writeable = False
    return a


@dataclass(frozen=True, eq=False)
class Trajectory:
    """Samples every integration step from t = 0 to apogee, or to where failure stopped the flight.

    Altitude above sea level; an index is -1 when its event was not reached.
    """

    t_s: Vector
    altitude_m: Vector
    speed_mps: Vector  # air-relative
    mach: Vector
    qbar_pa: Vector
    air_angle_from_vertical_deg: Vector
    rail_exit_index: int
    burnout_index: int
    apogee_index: int  # last sample
    failure: str | None  # why the flight stopped before apogee


class _Air(NamedTuple):
    """Air-relative velocity (x, z), its magnitude, Mach number and dynamic pressure."""

    wx: float
    wz: float
    speed_mps: float
    mach: float
    qbar_pa: float


def _over_mach(t: float) -> str:
    return f"exceeds the model limit Mach {MACH_MAX} at t = {t:.3f} s"


class _Flight:
    def __init__(self, rocket: Rocket, motor: Motor, tilt_deg: float, wind_mps: float) -> None:
        self.rocket = rocket
        self.motor = motor
        # mass_props = fixed parts + propellant_mass(t); its CG and inertia per RK stage would dominate runtime.
        self.burnout_mass_kg = mass_props(rocket, motor, motor.burn_time_s).mass_kg
        tilt = math.radians(tilt_deg)
        self.rail = (math.sin(tilt), math.cos(tilt))
        # Wind blows from the tilt direction back toward the launcher: a headwind for the ascent.
        self.wind_x = -wind_mps

    def mass_kg(self, t: float) -> float:
        """Rocket mass [kg] at time t [s]."""
        return self.burnout_mass_kg + self.motor.propellant_mass(t)

    def air(self, altitude_m: float, vx: float, vz: float) -> _Air:
        """Air-relative state at the given altitude and ground velocity."""
        wx, wz = vx - self.wind_x, vz
        speed = math.hypot(wx, wz)
        return _Air(wx, wz, speed, *mach_qbar(speed, altitude_m))

    def accel(self, t: float, s: Vector, on_rail: bool) -> Vector:
        """Time derivative of the state (x, z, vx, vz) at time t."""
        _, z, vx, vz = (float(v) for v in s)
        motor_on = t < self.motor.burn_time_s
        thrust = self.motor.thrust(t) if motor_on else 0.0
        m = self.mass_kg(t)
        altitude = self.rocket.launch.site_altitude_m + z
        wx, wz, speed, mach, qbar = self.air(altitude, vx, vz)
        cd = drag(self.rocket, self.motor, mach, altitude, motor_on).total
        drag_n = qbar * cd * self.rocket.ref_area_m2

        if on_rail:
            ex, ez = self.rail
            drag_along = -drag_n * (wx * ex + wz * ez) / speed if speed > 0.0 else 0.0
            a = (thrust + drag_along) / m - G0_MS2 * ez
            if a < 0.0 and vx * ex + vz * ez <= 0.0:
                a = 0.0
            return np.array([vx, vz, a * ex, a * ez])

        if speed == 0.0:
            raise AeroError(f"t = {t:.3f} s: zero air speed off the rail, body axis undefined")
        ux, uz = wx / speed, wz / speed
        f = (thrust - drag_n) / m
        return np.array([vx, vz, f * ux, f * uz - G0_MS2])


def fly(
    rocket: Rocket,
    motor: Motor,
    launch_tilt_deg: float = 0.0,
    wind_mps: float = 0.0,
) -> Trajectory:
    """Integrate the flight with fixed-step RK4 until apogee or a design failure; raises AeroError."""
    if not 0.0 <= launch_tilt_deg < 90.0:
        raise AeroError(f"launch tilt {launch_tilt_deg!r} deg outside [0, 90)")
    if not (math.isfinite(wind_mps) and wind_mps >= 0.0):
        raise AeroError(f"wind {wind_mps!r} m/s must be a finite non-negative speed")

    flight = _Flight(rocket, motor, launch_tilt_deg, wind_mps)
    ex, ez = flight.rail
    rail_length = rocket.launch.rail_length_m
    burn = motor.burn_time_s
    state = np.zeros(4)
    t_s: list[float] = []
    alt: list[float] = []
    speed_mps: list[float] = []
    mach_s: list[float] = []
    qbar_s: list[float] = []
    angle: list[float] = []
    rail_exit_index = burnout_index = -1
    failure = None
    n = 0
    while True:
        t = n * DT_S
        x, z, vx, vz = (float(v) for v in state)
        on_rail = x * ex + z * ez < rail_length
        altitude = rocket.launch.site_altitude_m + z
        wx, wz, speed, mach, qbar = flight.air(altitude, vx, vz)
        if mach > MACH_MAX:
            failure = f"{_over_mach(t)} (Mach {mach:.3f})"
            break
        t_s.append(t)
        alt.append(altitude)
        speed_mps.append(speed)
        mach_s.append(mach)
        qbar_s.append(qbar)
        # Body axis taken as a line: the tail-first velocity at apogee must not read as 180 deg.
        angle.append(launch_tilt_deg if on_rail else math.degrees(math.atan2(abs(wx), abs(wz))))
        if burnout_index < 0 and t >= burn:
            burnout_index = n
        if rail_exit_index < 0 and not on_rail:
            rail_exit_index = n
        if rail_exit_index >= 0 and vz <= 0.0:
            break
        if on_rail and t >= burn:
            failure = f"still on the {rail_length} m rail at burnout t = {burn} s"
            break
        if t >= MAX_FLIGHT_TIME_S:
            failure = f"no apogee within {MAX_FLIGHT_TIME_S} s"
            break
        try:
            state = rk4_step(functools.partial(flight.accel, on_rail=on_rail), t, state, DT_S)
        except MachOutOfRange:
            failure = _over_mach(t)
            break
        n += 1
    if failure is None and burnout_index < 0:
        failure = f"apogee at t = {t:.3f} s precedes burnout at {burn} s"

    return Trajectory(
        t_s=_frozen(t_s),
        altitude_m=_frozen(alt),
        speed_mps=_frozen(speed_mps),
        mach=_frozen(mach_s),
        qbar_pa=_frozen(qbar_s),
        air_angle_from_vertical_deg=_frozen(angle),
        rail_exit_index=rail_exit_index,
        burnout_index=burnout_index,
        apogee_index=len(t_s) - 1,
        failure=failure,
    )
