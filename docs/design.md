# Design notes

Rationale behind non-obvious choices in the firmware and host tests, grouped by module. Code comments point here by anchor.

## Airframe parameters

All airframe-dependent defaults live in `Core/Inc/config/airframe.h`. The current values are for the nominal reference rocket, `tools/aero/rockets/nominal.toml` (Cesaroni K360), and must be re-derived for a new airframe. The attitude-controller values are provisional until tuned in the 6DOF simulator. The nominal flight profile, vertical rail and no wind (`acs5_aero.trajectory.fly`), times from ignition:

| Quantity | Value |
|---|---|
| Launch confirmation | about 1.0 s, 31 m AGL, dynamic pressure about 2.5 kPa |
| Burnout | 3.5 s, 401 m AGL |
| Burnout speed | 209.4 m/s |
| Dynamic pressure at burnout | 25.8 kPa |
| Apogee | 17.8 s, 1603 m AGL |
| Coast, burnout to apogee | 14.3 s |

- `AIRFRAME_CANARD_LOCK_TRAVEL_S`: time the mechanical canard lock needs to clear after it is commanded open, before the servos may push against it.
- `AIRFRAME_ARM_MIN_ALTITUDE_M`: see [Altitude floor](#altitude-floor).
- `AIRFRAME_MAX_BURN_S`: forces ACCELERATION to FREE_FLIGHT if burnout is never seen, for example with a frozen accelerometer. It must exceed the real burn with margin: 7 s against the nominal 3.5 s.
- `AIRFRAME_MAX_COAST_S`: forces FREE_FLIGHT to FALLING if the barometer never reports apogee. It must exceed the real coast with margin: 25 s against the nominal 14.3 s.
- `AIRFRAME_LAUNCH_CONFIRM_*`: after this long in ACCELERATION, a launch is undone if the barometer climbed less than the baro threshold and the IMU-integrated climb is below the IMU threshold. A launch that stands at that tick is confirmed, which [arming](#arming-trigger) waits for. Burnout is not counted before this point, so every motor flown must burn longer than `AIRFRAME_LAUNCH_CONFIRM_S`.
- `AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG`: direction of the pitch-over as a body azimuth, degrees from +X_b toward +Y_b; `maneuver_dir_w` (`control/tilt_setpoint.c`) maps it to the world-horizontal direction the attitude controller tilts toward.
- `AIRFRAME_TILT_ANGLE_DEG`, `AIRFRAME_VERTICAL_TIME_S`, `AIRFRAME_TILT_MAX_RATE_DEGS`, `AIRFRAME_TILT_MAX_ACCEL_DEGS2`: the pitch-over profile, see [Maneuver sequence](#maneuver-sequence).
- `AIRFRAME_ATT_KP`, `AIRFRAME_RATE_KP_PY`, `AIRFRAME_RATE_KI_PY`, `AIRFRAME_RATE_KP_ROLL`, `AIRFRAME_RATE_KI_ROLL`: outer-loop and rate-loop gains of the attitude controller, see [Tilt outer loop](#tilt-outer-loop), [Rate loops and integrator](#rate-loops-and-integrator) and [Gain tuning](#gain-tuning).
- `AIRFRAME_ATT_RATE_LIMIT_DEGS`: norm clamp of the outer loop's pitch/yaw rate setpoint, see [Tilt outer loop](#tilt-outer-loop).
- `AIRFRAME_RATE_INT_LIMIT_DEG`: per-axis integrator clamp of the attitude controller, a deflection; must exceed the deflection that cancels the worst credible trim on that axis.
- `AIRFRAME_ATT_QBAR_REF_PA`: nominal burnout dynamic pressure, where the attitude gains apply unscaled, see [Scheduling on dynamic pressure](#scheduling-on-dynamic-pressure).
- `AIRFRAME_GAIN_SCALE_MIN`, `AIRFRAME_GAIN_SCALE_MAX`: clamp of the gain scale `qbar_ref/qbar`.
- `AIRFRAME_QBAR_FLOOR_PA`: about 17 m/s, roughly 1.7 s before apogee on the nominal rocket. Below it the attitude controller drops the proportional paths and holds the integrators, see [Low dynamic pressure hold](#low-dynamic-pressure-hold). The gain-scale clamp (at most 50 times, relative to `AIRFRAME_ATT_QBAR_REF_PA`) stops compensating at 517 Pa, above the floor; between the two the loop gain falls with qbar, to about 0.29 of its tuned value at the floor.
- `AIRFRAME_ABORT_DEBOUNCE_S`, `AIRFRAME_RECOVER_DEBOUNCE_S`: consecutive faulted and healthy time before the attitude controller aborts and resumes, see [Data-fault abort and resume](#data-fault-abort-and-resume).
- `AIRFRAME_MAX_DEFLECTION_DEG`: mechanical canard deflection limit, enforced by the mixer and the servo bank.
- `AIRFRAME_CANARD_SLEW_DEGS`: canard slew rate, enforced by the attitude controller and the servo bank, see [Servo slew limit](#servo-slew-limit).
- `AIRFRAME_CANARD_ROLL_POS_DEG`: roll position φ_i of canard i (J4 CH(2+i)), degrees from +X_b toward +Y_b. `att_ctrl_config_default` reads it into the attitude-controller config, which passes it to the mixer (`control/mixer_x.c`); the host simulator places the canards from it.
- `AIRFRAME_CANARD_SERVO_SIGN`: per-channel servo direction that makes δ_i > 0 a positive roll moment, the convention of `docs/aero_format.md`. A wrong entry turns that canard against every command. Both arrays hold placeholders until measured with `docs/bench/servo_bench.md`; the airframe does not fly before that test.

## Control loop rate

`CONTROL_TICK_MS` in `Core/Inc/utils/control_rate.h` is the single statement of the loop rate. The flight task derives its tick period from it, the estimator and the attitude controller default `dt_s` to it, and the host tests integrate their plants on it. Every rate-dependent count (flight-task loop intervals, tick-denominated debounces in `flight_sm` and `att_ctrl`) goes through `SEC_TO_TICKS` / `HZ_TO_TICKS`; a bare tick literal would be silently rescaled by a rate change.

The period, not the rate, is primary. The loop wakes on `osDelayUntil` against a 1 kHz FreeRTOS tick, so only whole-millisecond periods are schedulable, and `dt` must be the period actually slept. A rate chosen independently could be one the scheduler rounds away, leaving `dt` describing a loop that does not exist.

## Arming

### Arming trigger

The canard lock opens at launch detection, on entry to ACCELERATION, and closes in STANDBY. Once it has cleared and the altitude floor is passed, the canards [hold the roll rate](#roll-hold-before-arming) until the controller arms; on the pad the floor keeps them neutral through a false launch, and the return to STANDBY closes the lock again.

The controller arms on the first tick in ACCELERATION or FREE_FLIGHT that meets all of:

- the flight state machine has confirmed the launch (`flight_sm_t.launch_confirmed`, set `AIRFRAME_LAUNCH_CONFIRM_S` after launch detection when the launch is not undone);
- the lock has been open for `lock_travel_ticks`;
- the barometric datum is set;
- barometric AGL is at or above the [altitude floor](#altitude-floor).

The pitch-over is flown during the motor burn, so every tick of delay comes out of the powered phase. Launch confirmation is the trigger: it already requires a debounced launch detection that the barometer and IMU climb check did not undo, a far stronger statement about not being on the pad than any altitude threshold. On the nominal rocket it comes about 1.0 s after ignition at 31 m; the lock has been open for that whole second, and the floor was crossed at about 0.7 s, so neither delays arming.

Arming is one-way per flight. Dropping back to disarmed would clear the whole controller state and restart the maneuver from wherever the airframe then points. Leaving ACCELERATION and FREE_FLIGHT, which after a confirmed launch means entering FALLING, disarms permanently. Altitude is not consulted for disarming: a barometric error through the floor would end control for the rest of the flight.

### Roll hold before arming

From the tick the lock has cleared in ACCELERATION or FREE_FLIGHT, with the baro datum set and the [altitude floor](#altitude-floor) passed, until arming, the attitude controller is in ROLL_HOLD: it runs only its roll loop, with a zero rate setpoint, and leaves pitch and yaw neutral. A gyro fault goes through the same [abort and resume](#data-fault-abort-and-resume) as an armed phase; the quaternion is not needed. A tail fin cant spins the rocket up from rail exit; holding roll from the lock lets the roll integrator build the trim before the pitch-over and carries it into arming. Arming during an ABORT from ROLL_HOLD resumes into VERTICAL. Leaving the hold without arming, by returning to STANDBY, clears the controller state.

### Altitude floor

Altitude is only a ground interlock. Launch confirmation passes on IMU evidence alone, so a sustained accelerometer error on the pad can confirm a launch that never happened; the barometric floor does not depend on the IMU and keeps the controller disarmed on the ground. It is not a trigger and must not be tuned like one.

The input is raw barometric AGL on a vehicle at tens of metres per second, where port and boundary-layer effects bias the reading and the sensor lags. The floor sits under the launch-confirmation altitude minus the worst credible baro error, so it does not delay arming in a real flight, while staying far above anything the pad can produce.

## Flight state machine

### Baro velocity

`flight_sm` differences barometric altitude over a fixed minimum span (`baro_vel_min_span_s`), not over every publish interval, then low-passes the result with time constant `baro_vel_tau_s`; the per-sample filter coefficient is derived from the measured interval, so the response does not depend on the baro cadence.

Differencing altitude over a span S gives velocity noise sigma_h * sqrt(2) / S, so the span sets the SNR, and the low-pass recovers only sqrt(S / tau) of what a short span throws away. The MS5611 at OSR 4096 resolves about 1.2 Pa RMS (about 0.1 m); over 0.05 s with tau 0.34 s that leaves roughly 1 m/s of noise on vz, already the width of the -1.0 m/s apogee gate. Differencing across every publish would scale that by sqrt(0.05 / dt) and drown the gate; compensating with tau alone would need tau near 2 s, slower than the altitude-drop term the apogee gate is ANDed with. So the span is fixed and the publish rate is free to change.

The low-pass has no path back out of NaN, and `baro_vel_z` feeds the only exits from FREE_FLIGHT and FALLING, so non-finite samples and intervals are rejected before they reach it.

## Attitude controller

`control/att_ctrl.c` flies the pitch-over during the motor burn: it holds the body axis vertical, tilts it by `tilt_angle_rad` toward a world-horizontal direction, holds the tilt, and from burnout returns to vertical until disarmed. Three body-axis rate loops drive all four canards through the X-layout mixer (`control/mixer_x.c`). Canard deflections follow `docs/aero_format.md`: δ_i > 0 is a positive roll moment.

### Maneuver sequence

The setpoint is a tilt vector (`control/tilt_setpoint.h`): world horizontal, pointing where the nose leans, its magnitude the angle of body +Z from world up. Every setpoint move is a straight path from the current setpoint, profiled by a trapezoid (`tilt_max_rate_rads`, `tilt_max_accel_rads2`) that starts from rest.

| Phase | Entered | Setpoint target |
|---|---|---|
| VERTICAL | first armed tick | vertical |
| TILT | armed time reaches `vertical_time_s` | `tilt_angle_rad` along `dir_w` |
| HOLD | the TILT path is complete | unchanged |
| RETURN | `burnout` in VERTICAL, TILT or HOLD | vertical, until disarmed |
| ABORT | data fault, see [Data-fault abort and resume](#data-fault-abort-and-resume) | frozen |

On the first armed tick the setpoint starts at the measured body axis, so arming on a tilted rail or after weathercocking commands no step. Burnout retargets from the current setpoint, so a motor that burns out mid-tilt turns back without a jump. A non-finite or zero `dir_w` is no maneuver direction: the TILT target is vertical.

With the nominal values the tilt is a 0.5 s triangle profile (10 deg at 40 deg/s peak, 160 deg/s²) starting 0.25 s after arming. On the nominal rocket arming comes about 1.0 s after ignition, so the tilt runs from about 1.25 s to 1.75 s and HOLD lasts until burnout at 3.5 s.

### Maneuver direction

`flight_tick` (`flight/flight_core.c`) gives the controller its tilt direction `dir_w`, latched once per launch: on the tick of the STANDBY → ACCELERATION transition it is `maneuver_dir_w` of `AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG` at the attitude of the last STANDBY tick. The body azimuth names a side of the airframe as it stands on the rail, so the direction is fixed in the world before ignition and roll during the boost does not turn it. A false launch returns to STANDBY, and the next launch detection latches the direction again.

### Tilt outer loop

The tilt error is the rotation that turns the body axis z_w = q·(0, 0, 1) onto the setpoint axis a_w: about e_w = z_w × a_w, by atan2(|e_w|, z_w·a_w). Resolved in body axes, the X and Y components of its direction set the pitch and yaw rate setpoints, of magnitude `kp_att` times the angle with the vector norm clamped to `rate_limit_rads`. The roll-rate setpoint is zero; the roll angle is not controlled. The loop is proportional on the tilt error only. The axis-angle form has no singularity at vertical and does not depend on the roll angle.

### Rate loops and integrator

Each body axis, X (pitch), Y (yaw) and Z (roll), runs a PI loop on its rate. The proportional term is not filtered: a low-pass there adds phase lag at the short-period frequency of a light, effective airframe (7 to 9 Hz near burnout), where the servo lag already takes most of the margin. The three commands go to the mixer, which scales all four canards by one factor when one would exceed `max_deflection_rad`, keeping the direction of the commanded moment. Each canard is then slew-limited.

There is no derivative term: differentiating the raw gyro at the loop rate multiplies sensor noise by 1/dt, and the airframe supplies its own rate damping.

The integrator cancels standing trim moments: fin misalignment in roll, thrust misalignment and asymmetric drag in pitch and yaw. Its clamp `rate_int_limit_rad` is a deflection, per axis. Integration on an axis stops while the mixer scaled the previous tick's output down and that axis's error has the sign of its command: the canards are at the limit, and accumulating further would only have to unwind later. An error that unwinds the command still integrates.

### Gain tuning

The airframe is statically stable, so a canard deflection sets an angle of attack (about δ/3.4 at burnout) rather than an angular acceleration, and the attitude turns only as fast as that angle of attack turns the flight path. Below the short-period frequency (about 31 rad/s at burnout on the nominal rocket) the canard-to-rate gain is small, so the rate loops need strong integral action: an integral time `kp / ki` of about 0.05 s in pitch and yaw and 0.04 s in roll. The proportional gain is held down by the light, effective corner of the Monte Carlo (inertia ×0.5, effectiveness ×2), whose short period at 7 to 9 Hz goes unstable with more phase-lagged rate feedback.

### Scheduling on dynamic pressure

Canard authority is proportional to dynamic pressure qbar. On the nominal rocket qbar runs from about 2.5 kPa at arming to 25.8 kPa at burnout and falls to `qbar_floor_pa` before apogee. Both gains of every rate loop are multiplied by `qbar_ref_pa / qbar`, clamped to [`gain_scale_min`, `gain_scale_max`] = [0.5, 50], a range of 100×. `qbar_ref_pa` is the nominal burnout value: the scale is about 10 at arming and 1 at burnout, and reaches its upper clamp at 517 Pa late in the coast. P and I scale together, so the integral time does not change with airspeed; the integrator clamp is a deflection limit and does not scale.

The upper clamp is required: the ratio diverges as qbar goes to zero, and an unbounded gain would chase gyro noise into the stops.

A non-positive or non-finite qbar is the absence of a measurement: scale 1, floor not applied, so a caller without airspeed gets the fixed-gain controller.

`flight_tick` computes qbar from the estimator velocity and an air density. With a valid baro sample the density is p/(R·T) of that sample, and the sample becomes the anchor: its pressure, temperature and the estimator altitude.

Without a valid sample, the density is the anchor carried to the current estimator altitude along the ISA troposphere (−6.5 K/km, hydrostatic), so a barometer lost in flight keeps the schedule and the floor. The estimator altitude then integrates the IMU alone and drifts by metres over the 15 s window; a real lapse rate changes the density at 1.5 km by a few percent. Both are far inside the canard effectiveness spread the gains tolerate.

qbar is unknown only before the first valid sample.

### Low dynamic pressure hold

Below `qbar_floor_pa` the proportional paths are dropped and the mixer receives the three integrators, held at their last values. A standing trim moment and the canard authority opposing it both scale with qbar, so the deflection that cancels the trim is the same at every airspeed; the proportional paths at the clamped gain would act on gyro noise with no authority behind them. The sequencer keeps running.

### Data-fault abort and resume

A data fault is a rejected quaternion (`q_valid` false or a non-finite component), a non-finite gyro sample or a stale gyro. ABORT requires `abort_debounce_ticks` consecutive faulted ticks (16 ms), so a single dropped sample or estimator blip does not end the maneuver. Before the debounce expires, a faulted tick keeps the previous rate setpoint when the quaternion is bad, and keeps the previous canard command, with the integrators untouched, when the gyro is bad.

In ABORT the canards slew to neutral and the integrators are held. After `recover_debounce_ticks` (250 ms) of consecutive healthy ticks the controller returns to the phase it left, with the setpoint restarted at the measured body axis and moving toward that phase's target, so drift during the fault is not a step on resume. Recovery is much slower than abort, so an intermittent fault cannot cycle the controller through ABORT. Burnout during ABORT makes RETURN the phase to resume. Armed time keeps counting through ABORT.

Angular rate and attitude are not checked: there is no abort on either. The sign chain from rate error to canard moment is tested by `test/host/sim/test_mixer_plant.c`, which composes the mixer with the simulator plant, and the servo signs are measured with `docs/bench/servo_bench.md`.

## Attitude estimator

### Accel corrections are gated by flight phase

During powered flight and coast the accelerometer measures thrust and drag, not gravity. Coast drag reads a few tenths of a g pointing aft; levelling against it drives the estimate toward inverted, and the attitude controller reads its tilt from the same quaternion. A gravity-magnitude window cannot tell gravity from drag (a decelerating airframe can read about 1 g, and the margin moves with mass and drag coefficient), so the flight phase (`corrections_inhibited`) gates both the accel and mag corrections; the magnitude window remains only as a check against a faulty sensor.

### Pad stillness gate

The gyro bias learns on the pad only after `still_time_s` (3 s) of continuous stillness: every gyro axis below `still_rate_max_rads`, |accel| within `still_mag_tol` of g, and the gravity direction within `still_tilt_rad` (0.1°) of where the still run began. The direction is low-passed with `still_dir_tau_s` (0.5 s) before that test: the run needs 1500 consecutive passes, and a per-sample test fails on a single accel noise spike. The low-pass also delays the detection of slow motion, so learning runs ahead of the published `gyro_bias`: a checkpoint of it is published every `still_learn_delay_s` (0.6 s, longer than the low-pass), and a break of the still run discards everything not yet published. Gyro samples from the start of an undetected movement therefore never reach the bias.

### Attitude recovery after an IMU stall

Gravity seeding reads the accelerometer as gravity, so it is gated with the corrections: an IMU stall that clears mid-coast would otherwise rebuild the attitude from the drag vector and call it valid. With nothing to rebuild from in flight, validity instead returns on the quaternion already held. A stall stops the quaternion being advanced; it does not corrupt it, and the cost is the drift accumulated over the stall. The alternative is unrecoverable loss of attitude for the rest of the flight, which holds the attitude controller in ABORT.

## Flight task

### Standby drift reset ordering

On the pad the flight task periodically resets the attitude estimator's velocity, position and accel averaging ring to discard accumulated drift; the accel and gyro biases and the Mahony integral are kept, since the accel bias converges over about 100 s. The reset runs after the log and telemetry blocks of the same tick. `STANDBY_RESET_INTERVAL` is a whole multiple of both cadences, so resetting first would make every reset-tick log row show zeroed velocity/position and an identity attitude, losing the one sample per period that records how much drift was discarded. The reset is safe at that point because `flight_sm` reads only `az_mps2` in STANDBY and the reset leaves `acc_original` untouched.

## Memory and DMA

The D-cache is off, so DMA buffers (`.dma_buf`: GNSS RX ring, FatFs windows, SD write buffer) need no cache maintenance. Enabling the D-cache requires a non-cacheable MPU region over `.dma_buf`. The control loop uses a small fraction of its 2 ms tick, so the D-cache stays off until the `busy=` telemetry on hardware shows a need.

## IMU (IIM-42653)

### IMU UI filter bandwidth

The control loop samples the data registers at 500 Hz, so anything above 250 Hz aliases. With the 2nd-order UI filter at ODR 1 kHz (datasheet filter table):

| Setting | 3 dB corner | Noise bandwidth | Group delay |
|---|---|---|---|
| ODR/4 | 230.7 Hz (at Nyquist) | 223.7 Hz | 2.1 ms |
| ODR/8 | 117.5 Hz | 122.7 Hz | 3.2 ms |

ODR/8 is used for both gyro and accel. It adds 1.1 ms of phase lag in the rate loops on top of the 2 ms sample-and-hold; any rate-loop retune must budget for it.

## Servos (SRT T75 HV)

### Servo slew limit

The datasheet speed is 0.16 s/60° at 6 V (the lowest rated supply), 375 °/s. The pulse moves in whole microseconds, and at 11.111 µs/° and a 2 ms tick 375 °/s is 8.3 µs per tick; `AIRFRAME_CANARD_SLEW_DEGS` takes the whole 8 µs step, 360 °/s. The attitude controller limits its commands to this rate, and the servo bank applies the same rate to the pulse, so the bank binds only on pulse rounding and on the servo bench build, which has no controller. The datasheet figure is no-load: under hinge moment the horn moves slower.

## Aerodynamic model

### Canard–tail interaction

`tools/aero` computes each fin set in isolation (Barrowman 1967). The effect of the canard wake on the tail fins is not modelled:

- **Pitch and yaw.** The change in tail normal force caused by deflected canards has no separate term. It is covered by the Monte Carlo spread of canard effectiveness, ×0.7 to ×2.
- **Roll.** The tail roll moment induced by the canard wake is a separate Monte Carlo parameter, from −0.5× to +1× the canard roll moment. A negative value means the tail counter-torque cancels part of the canard roll moment.

### Reference airframe checks

`acs5_aero.checks.run_checks` evaluates a rocket file against the mission. `tools/aero/rockets/nominal.toml` is a virtual reference airframe that passes all of them; its point masses are estimates until the real airframe is weighed.

| Check | Threshold | Flight |
|---|---|---|
| Static margin, canards included | ≥ 1.5 calibres every 10 ms from rail exit to apogee, and at burnout and apogee | nominal: vertical rail, no wind |
| Coast, burnout until qbar first drops below `qbar_floor_pa` (apogee if it never does) | ≥ 5 s | nominal |
| Mach number | ≤ 0.8 anywhere; the flight stops where it would exceed it | nominal and worst case |
| Canard authority | body axis reaches vertical before the window ends | worst case: 10° rail tilt, 10 m/s headwind |

The nominal airframe is designed for a burnout margin of 1.7 to 2.3 calibres.

Canard authority is checked by `turn_to_vertical`, a planar point-mass coast integrated with RK4 at 5 ms:

- Initial state: air-relative speed, path angle from vertical γ and altitude at burnout of the worst-case flight. Mass and CG are the burnout values and stay constant.
- A constant wind does not change the dynamics in the air-relative frame, so the turn is integrated without wind.
- Equations: dV/dt = −D/m − g·cos γ, dγ/dt = (g·sin γ − L/m)/V, dh/dt = V·cos γ, with L = q·S_ref·CNα_total(M)·α and D from the motor-off drag.
- α = min(γ, α_trim(M)), where α_trim is the full-deflection trim angle with canard stall included. While γ > α_trim the canards hold full trim; once γ ≤ α_trim the body axis γ − α is vertical and α = γ keeps it there.
- The window ends when qbar drops below `qbar_floor_pa` or the path reaches horizontal (apogee).
- The check fails if the body axis has not reached vertical by the end of the window.
- The burnout path angle comes from a point-mass trajectory that aligns the body with the airflow at rail exit, so it is an upper bound on the weathercocking, not a controller design point.

## Host tests and simulator

### 6DOF plant

`test/host/sim/plant.c` flies the `.aero` model (`docs/aero_format.md`) as a rigid body, integrated with RK4 at 0.5 ms, four steps per control tick. It models:

- mass, CG, roll and transverse inertia interpolated in time from the motor table; thrust along the body axis at the nozzle, with an optional misalignment;
- the launch rail: the rocket slides along it with its attitude fixed until it has travelled the rail length;
- from the Mach table: axial drag (motor on and off), nose and tail normal force at their centres of pressure from the local flow, including the flow induced by the body rate; four canards with lift clamped at the stall angle and their roll forcing; tail and canard roll damping; the roll moment of a common tail fin cant and a tail roll moment proportional to the canard roll moment;
- the ISA troposphere (ISO 2533) at the site altitude plus the CG height, and a wind constant over each control tick.

It does not model jet damping, the moment from the changing inertia (dI/dt·ω), wind shear, the canard wake on the tail fins in pitch and yaw, or Earth rotation; gravity is a constant `g0`. A Mach number above the last table row stops the flight with an error instead of extrapolating.

### Closed loop

`sim6dof --closed-loop` runs the production `flight_tick`, linked from `Core/Src`, against the plant. It refuses a model whose `canard_max_deflection_deg` differs from `AIRFRAME_MAX_DEFLECTION_DEG`, since the plant would then clamp the canards at another limit than the controller. The rocket rests on the rail for 30 s before ignition, enough for the estimator's 20 s gravity calibration and the baro datum. From ignition `flight_tick` runs every 2 ms and the servo model and the plant every 0.5 ms. The run ends at FALLING or 1 s after apogee.

Sensors (`test/host/sim/sensors.c`), white Gaussian noise from xorshift32 and Box–Muller, deterministic for a given `--seed`:

- IMU, every tick: the plant's specific force and body rate, accel noise 0.008 m/s² and gyro noise 0.06 °/s RMS per axis (the board at rest on a bench, ODR/8 filter), plus a constant gyro bias; read a whole number of 0.5 ms plant steps late (`imu_delay_ms`).
- Magnetometer, on the flight task's 100 Hz poll: a constant world field of {0, 20, −45} µT rotated into the body, noise 0.04 µT.
- Barometer: the MS5611 driver polled every 10 ms. A poll reads the pressure conversion started on the previous poll and publishes it; after every 16th pressure conversion a temperature conversion takes one poll, so that sample publishes one poll late and the next interval is 20 ms. Publish interval and sample age are those the driver reports. Pressure is ISA at the plant altitude with 1.2 Pa RMS noise; temperature is the ISA air temperature at the temperature conversion. A pressure sample is the plant state at the poll that reads it, not the 9 ms conversion that produced it. From `baro_fail_t_s` the barometer publishes nothing more.

Gusts (`test/host/sim/gust.c`): each world component, along and across the mean wind and vertical, is first-order Dryden noise (the longitudinal spectrum of MIL-F-8785C) of RMS `gust_intensity_mps`, with that standard's length scales: low-altitude below 1000 ft, 1750 ft from 2000 ft, linear between, height floored at 10 ft. It is advanced every control tick at the plant's airspeed and added to the steady wind; it draws from its own random stream, so gusts leave the sensor noise of a seed unchanged.

`--dispersion` ([format](dispersion_format.md)) sets the bias, delay, accel noise scale, gusts and barometer failure along with the rocket and launch departures; the bias residual `gyro_bias_residual_dps` is the largest axis difference between the injected bias and the estimator's at ignition.

Servos (`test/host/sim/servo_model.c`): each canard command goes through the flight build's pulse path (`servo_t75_math`: 1 µs pulse, per-channel limits and sign, slew limit), then the horn follows the pulse with a 30 ms first-order lag; the plant clamps it to the `.aero` maximum deflection.

The closed loop does not model the IMU filter bandwidth and aliasing, sensor scale factor, misalignment, accelerometer bias or clipping; magnetometer iron effects and the flight task's magnetometer magnitude check; barometer die-temperature lag and port effects; servo hinge-moment loading, backlash and pulse quantisation; the canard lock (the canards follow their commands from the start); the flight task's standby drift reset; or loop timing jitter.

The metrics (`test/host/sim/metrics.c`) are measured on the plant's attitude, so estimator error counts against the controller. The commanded direction is computed from the plant, not taken from `dir_w`: `AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG` made world-horizontal at the plant attitude on the rail at ignition; a wrong mapping in `maneuver_dir_w` shows up as a direction error. Definitions and thresholds are in [Acceptance](#acceptance).

`--check-nominal` exits 1 unless the [nominal criteria](#acceptance) hold, `--check-dispersed` unless the per-run criteria of the [Monte Carlo](#monte-carlo) hold. `ctest` runs the nominal flight on one seed, the dispersion files of `test/host/sim/scenarios/` (the slow, fast and windy corners and a barometer lost in TILT) with `--check-dispersed`, and the 500-run Monte Carlo gate. Other exit codes: 2 for a usage, `.aero`, dispersion or CSV file error, 3 for a plant error.

`--csv` writes one row per control tick (open loop: per tick from ignition). Plant truth: `t_s`, `pos_{x,y,z}_m` (world, pad origin, up), `vel_{x,y,z}_mps`, `q_w` … `q_z` (body → world), `ang_vel_{x,y,z}_dps` (body), `mach`, `qbar_pa`, `alpha_deg` (total angle of attack), `canard_{0..3}_deg` (horn deflection). Closed loop adds the flight software's `fin_cmd_{0..3}_deg`, `state`, `ctrl_arm`, `ctrl_phase` (names as in the [flight log CSV](log_format.md#csv-columns)) and the estimator's `est_q_w` … `est_q_z`.

### Acceptance

t0 is the first armed tick. The window runs from t0 to the first tick after burnout with the plant's dynamic pressure below `AIRFRAME_QBAR_FLOOR_PA`, or to apogee. Tilt is the angle of body +Z from world up.

| Metric | Measured |
|---|---|
| `pre_tilt_max_deg` | maximum tilt from t0 + 0.25 s to the tick TILT is entered, inclusive |
| `hold_tilt_min_deg`, `hold_tilt_max_deg` | tilt range from t0 + 1.0 s to burnout |
| `burnout_tilt_deg`, `burnout_dir_err_deg` | tilt and lean azimuth from the commanded direction, first tick at or after burnout |
| `return_t_s` | from burnout until the tilt stays below 2° to the window end; unknown if it is not below 2° there |
| `window_end_tilt_deg` | tilt at the window end |
| `max_roll_rate_dps` | maximum plant roll rate from t0 + 1.0 s to the window end |
| `saturation_frac` | share of window ticks with any canard command at `AIRFRAME_MAX_DEFLECTION_DEG` |
| `max_mach` | maximum Mach from ignition to the end of the run |

Every run must have the calibration and baro datum before ignition, arm, enter VERTICAL, TILT, HOLD and RETURN in that order with no other phase, stay at or below Mach 0.8 and produce no non-finite value. The nominal flight (vertical rail, no wind) must also meet:

| Criterion | Threshold |
|---|---|
| Vertical before the pitch-over | `pre_tilt_max_deg` ≤ 2° |
| Tilt held to burnout | `AIRFRAME_TILT_ANGLE_DEG` ± 2° |
| Tilt direction | \|`burnout_dir_err_deg`\| ≤ 5° |
| Return to vertical | `return_t_s` ≤ 2 s |
| Roll rate | `max_roll_rate_dps` ≤ 30 °/s |
| Canard saturation | `saturation_frac` ≤ 0.20 |

### Monte Carlo

`acs5-aero mc` (`tools/aero/src/acs5_aero/mc.py`) draws a dispersion file per run from one seed, flies each with `sim6dof --closed-loop --check-dispersed` and a sensor seed of its own, and keeps `results.csv` and the dispersion files of the runs that failed a criterion; each failed run is reproduced by the command the report prints. Ranges, uniform unless marked log-uniform (equal odds of halving and doubling):

| Departure | Range |
|---|---|
| inertia | ×0.5 to ×2, log-uniform |
| static margin | nominal ±1 calibre (CG shift) |
| canard effectiveness | ×0.7 to ×2, log-uniform |
| canard–tail roll interaction k_int | −0.5 to +1 |
| canard stall angle | 10° to 20° |
| drag coefficient | ×0.85 to ×1.15 |
| total impulse, burn time | ±5 % each |
| thrust misalignment | 0 to 0.25°, any azimuth |
| tail fin cant | ±0.25° |
| rail tilt | 0 to 10°, any azimuth; any pad roll |
| steady wind | 0 to 7 m/s from any azimuth, the launch wind limit; gust RMS 0 to 0.2 of the wind |
| raw gyro bias, per axis | ±0.15 °/s, learned on the pad by the estimator |
| accel noise | ×1 to ×3 the bench value |
| IMU delay | 0 to 4 ms |

Per run, `--check-dispersed` reports:

| Criterion (`pass_…`) | Holds when | Required share |
|---|---|---|
| `run_completed` | the requirements of every run above | 100 % |
| `burnout` | burnout tilt `AIRFRAME_TILT_ANGLE_DEG` ± 3° and \|`burnout_dir_err_deg`\| ≤ 10° | ≥ 95 % |
| `window_end_below_burnout` | `window_end_tilt_deg` below `burnout_tilt_deg` | 100 % |
| `window_end` | `window_end_tilt_deg` ≤ 5° | ≥ 95 % |
| `saturation` | `saturation_frac` ≤ 0.20 | 100 % |
| `gyro_bias` | `gyro_bias_residual_dps` ≤ 0.05 °/s | 100 % |

A run stopped by a plant error, such as Mach above the table, fails every criterion. The gate needs at least 500 runs. The report also gives the share of runs whose `max_roll_rate_dps` exceeds 30 °/s, without gating it: the roll rate peaks briefly while the roll integrator reaches its trim. The canard roll moment per degree varies about 46-fold across the ranges above (effectiveness, inertia and canard–tail interaction together), and roll gains that settle the weakest airframe faster set the strongest into a limit cycle.
