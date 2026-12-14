"""Mission checks of a rocket design: stability, coast length and canard authority."""

import functools
import math
from dataclasses import dataclass

import numpy as np

from acs5_aero.atmosphere import G0_MS2, mach_qbar
from acs5_aero.barrowman import canard_trim_alpha_deg, static_margin_cal, total_normal
from acs5_aero.drag import drag
from acs5_aero.errors import DesignError
from acs5_aero.mass import mass_props
from acs5_aero.motor import Motor
from acs5_aero.rocket import Rocket, check_motor_fit
from acs5_aero.trajectory import MAX_FLIGHT_TIME_S, Trajectory, Vector, fly, rk4_step

MIN_MARGIN_CAL = 1.5
MIN_COAST_S = 5.0
WORST_TILT_DEG = 10.0
WORST_WIND_MPS = 10.0

# Every fifth 2 ms sample: the margin drifts over tens of ms.
_MARGIN_STRIDE = 5
_TURN_DT_S = 0.005


@dataclass(frozen=True)
class CheckReport:
    """Check results; apogee above the launch site, angles in degrees, nan where not computable."""

    min_margin_cal: float
    burnout_margin_cal: float
    max_mach: float
    burnout_speed_mps: float
    apogee_m: float
    coast_above_floor_s: float
    burnout_air_angle_deg: float
    canard_trim_deg: float
    body_angle_at_window_end_deg: float
    time_to_vertical_s: float  # nan when the body never reaches vertical
    failures: tuple[str, ...]


@dataclass(frozen=True)
class BurnoutState:
    """Air-relative speed, path angle from vertical and altitude above sea level at burnout."""

    speed_mps: float
    path_angle_deg: float
    altitude_m: float


@dataclass(frozen=True)
class TurnResult:
    """Outcome of turn_to_vertical; time_to_vertical_s is nan when vertical is never reached."""

    time_to_vertical_s: float
    body_angle_at_window_end_deg: float
    window_s: float


def burnout_state(trajectory: Trajectory) -> BurnoutState:
    """State of the trajectory at its burnout sample."""
    i = trajectory.burnout_index
    return BurnoutState(
        speed_mps=float(trajectory.speed_mps[i]),
        path_angle_deg=float(trajectory.air_angle_from_vertical_deg[i]),
        altitude_m=float(trajectory.altitude_m[i]),
    )


def turn_to_vertical(rocket: Rocket, motor: Motor, state: BurnoutState) -> TurnResult:
    """Planar coast from burnout with alpha = min(path angle, canard trim alpha); raises AeroError."""
    props = mass_props(rocket, motor, motor.burn_time_s)
    m, x_cg = props.mass_kg, props.x_cg_m
    s_ref = rocket.ref_area_m2
    floor = rocket.mission.qbar_floor_pa

    def deriv(_t: float, s: Vector, cna: float, alpha_trim: float) -> Vector:
        v, gamma, h = (float(x) for x in s)
        mach, qbar = mach_qbar(v, h)
        cd = drag(rocket, motor, mach, h, motor_on=False).total
        lift = qbar * s_ref * cna * min(gamma, alpha_trim)
        return np.array(
            [
                -qbar * s_ref * cd / m - G0_MS2 * math.cos(gamma),
                (G0_MS2 * math.sin(gamma) - lift / m) / v,
                v * math.cos(gamma),
            ]
        )

    s = np.array([state.speed_mps, math.radians(state.path_angle_deg), state.altitude_m])
    t_vertical = math.nan
    n = 0
    while True:
        t = n * _TURN_DT_S
        v, gamma, h = (float(x) for x in s)
        mach, qbar = mach_qbar(v, h)
        alpha_trim = math.radians(canard_trim_alpha_deg(rocket, x_cg, mach))
        if math.isnan(t_vertical) and gamma <= alpha_trim:
            t_vertical = t
        if qbar < floor or gamma >= math.pi / 2 or t >= MAX_FLIGHT_TIME_S:
            body = gamma - min(gamma, alpha_trim)
            return TurnResult(t_vertical, math.degrees(body), t)
        cna = total_normal(rocket, mach).cna_per_rad
        s = rk4_step(functools.partial(deriv, cna=cna, alpha_trim=alpha_trim), t, s, _TURN_DT_S)
        n += 1


def run_checks(rocket: Rocket, motor: Motor) -> CheckReport:
    """Fly the nominal and worst-case flights and evaluate the mission checks; raises AeroError."""
    check_motor_fit(rocket, motor)
    failures: list[str] = []
    flight = fly(rocket, motor)
    worst_flight = fly(rocket, motor, WORST_TILT_DEG, WORST_WIND_MPS)
    for name, f in (("nominal", flight), ("worst-case", worst_flight)):
        if f.failure is not None:
            failures.append(f"{name} flight: {f.failure}")
    bo, last = flight.burnout_index, flight.apogee_index

    def x_cg(i: int) -> float:
        return mass_props(rocket, motor, float(flight.t_s[i])).x_cg_m

    def margin(i: int) -> float:
        return static_margin_cal(rocket, x_cg(i), float(flight.mach[i]))

    min_margin = burnout_margin = math.nan
    if flight.rail_exit_index >= 0:
        samples = {*range(flight.rail_exit_index, last + 1, _MARGIN_STRIDE), last}
        if bo >= 0:
            samples.add(bo)
        min_margin = min(margin(i) for i in samples)
        if min_margin < MIN_MARGIN_CAL:
            failures.append(f"static margin {min_margin:.2f} cal below {MIN_MARGIN_CAL} cal")

    coast = trim = math.nan
    if bo >= 0:
        x_cg_bo = x_cg(bo)
        burnout_margin = static_margin_cal(rocket, x_cg_bo, float(flight.mach[bo]))
        try:
            trim = canard_trim_alpha_deg(rocket, x_cg_bo, float(flight.mach[bo]))
        except DesignError as e:
            failures.append(f"canard trim undefined: {e}")
    if bo >= 0 and flight.failure is None:
        floor = rocket.mission.qbar_floor_pa
        below = np.flatnonzero(flight.qbar_pa[bo + 1 : last + 1] < floor)
        coast_end = bo + 1 + int(below[0]) if below.size else last
        coast = float(flight.t_s[coast_end] - flight.t_s[bo])
        if coast < MIN_COAST_S:
            failures.append(f"coast above qbar floor {coast:.2f} s below {MIN_COAST_S} s")

    worst = burnout_state(worst_flight) if worst_flight.burnout_index >= 0 else None
    turn = TurnResult(math.nan, math.nan, math.nan)
    if worst is not None:
        try:
            turn = turn_to_vertical(rocket, motor, worst)
        except DesignError as e:
            failures.append(f"turn to vertical undefined: {e}")
        else:
            if math.isnan(turn.time_to_vertical_s):
                failures.append(
                    f"body not vertical within the {turn.window_s:.2f} s window"
                    f" ({turn.body_angle_at_window_end_deg:.1f} deg off, needs 0;"
                    f" {WORST_TILT_DEG} deg tilt, {WORST_WIND_MPS} m/s wind)"
                )

    return CheckReport(
        min_margin_cal=min_margin,
        burnout_margin_cal=burnout_margin,
        max_mach=float(max(flight.mach.max(), worst_flight.mach.max())),
        burnout_speed_mps=float(flight.speed_mps[bo]) if bo >= 0 else math.nan,
        apogee_m=float(flight.altitude_m[last]) - rocket.launch.site_altitude_m if flight.failure is None else math.nan,
        coast_above_floor_s=coast,
        burnout_air_angle_deg=worst.path_angle_deg if worst is not None else math.nan,
        canard_trim_deg=trim,
        body_angle_at_window_end_deg=turn.body_angle_at_window_end_deg,
        time_to_vertical_s=turn.time_to_vertical_s,
        failures=tuple(failures),
    )
