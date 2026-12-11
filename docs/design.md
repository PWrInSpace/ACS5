# Design notes

Rationale behind non-obvious choices in the firmware and host tests, grouped by module. Code comments point here by anchor.

## Airframe parameters

All airframe-dependent defaults live in `Core/Inc/config/airframe.h`. The current values are for the nominal reference rocket, `tools/aero/rockets/nominal.toml` (Cesaroni K360), and must be re-derived for a new airframe. The roll-controller gains and `AIRFRAME_QBAR_REF_PA` were tuned on Joust 1 (K353); the attitude-controller values are provisional until tuned in the 6DOF simulator. The nominal flight profile, vertical rail and no wind (`acs5_aero.trajectory.fly`), times from ignition:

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
- `AIRFRAME_MAX_COAST_S`: forces FREE_FLIGHT to FALLING if the barometer never reports apogee. It must exceed the real coast with margin: 25 s against the nominal 14.3 s.
- `AIRFRAME_LAUNCH_CONFIRM_*`: after this long in ACCELERATION, a launch is undone if the barometer climbed less than the baro threshold and the IMU-integrated climb is below the IMU threshold. A launch that stands at that tick is confirmed, which [arming](#arming-trigger) waits for. Burnout is not counted before this point, so every motor flown must burn longer than `AIRFRAME_LAUNCH_CONFIRM_S`.
- `AIRFRAME_ROLL_PROFILE_MAX_RATE_RADS`, `AIRFRAME_ROLL_PROFILE_MAX_ACCEL_RADS2`: the trapezoid the 90 deg rotation follows; bounded by canard authority at the dynamic pressures of the early coast. The rate-loop clamp `rate_limit_rads` (120 deg/s) must stay above the profile rate.
- `AIRFRAME_ROLL_KP_ANGLE`, `AIRFRAME_ROLL_KP_RATE`, `AIRFRAME_ROLL_KI_RATE`: see [Roll gain tuning](#roll-gain-tuning). The integral time `kp_rate / ki_rate` is 1 s: slow next to the rate loop, fast next to the coast. Retuning `kp_rate` must carry `ki_rate` with it.
- `AIRFRAME_ROLL_RATE_INT_LIMIT_RAD`: must exceed the deflection that cancels the worst credible trim. On Joust 1, half a degree of aft-fin misalignment needs about 4 deg of canard to cancel.
- `AIRFRAME_QBAR_REF_PA`: the dynamic pressure the rate-loop gains were tuned at, the Joust 1 burnout value.
- `AIRFRAME_QBAR_FLOOR_PA`: about 17 m/s, roughly 1.7 s before apogee on the nominal rocket. Below it the canards have about a twenty-fourth of their authority at `AIRFRAME_QBAR_REF_PA` and the gain-scale clamp has run out of room to compensate. See [Qbar floor](#qbar-floor).
- `AIRFRAME_MAX_DEFLECTION_RAD`: mechanical canard deflection limit.
- `AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG`: direction of the pitch-over as a body azimuth, degrees from +X_b toward +Y_b; `maneuver_dir_w` (`control/tilt_setpoint.c`) maps it to the world-horizontal direction the attitude controller tilts toward.
- `AIRFRAME_TILT_ANGLE_DEG`, `AIRFRAME_VERTICAL_TIME_S`, `AIRFRAME_TILT_MAX_RATE_DEGS`, `AIRFRAME_TILT_MAX_ACCEL_DEGS2`: the pitch-over profile, see [Maneuver sequence](#maneuver-sequence).
- `AIRFRAME_ATT_KP`, `AIRFRAME_RATE_KP_PY`, `AIRFRAME_RATE_KI_PY`, `AIRFRAME_RATE_KP_ROLL`, `AIRFRAME_RATE_KI_ROLL`: outer-loop and rate-loop gains of the attitude controller, see [Tilt outer loop](#tilt-outer-loop) and [Rate loops and integrator](#rate-loops-and-integrator). The integral time `kp / ki` is 1 s on every axis; retuning a `KP` must carry its `KI` with it.
- `AIRFRAME_RATE_INT_LIMIT_RAD`: per-axis integrator clamp of the attitude controller, a deflection; must exceed the deflection that cancels the worst credible trim on that axis.
- `AIRFRAME_ATT_QBAR_REF_PA`: nominal burnout dynamic pressure, where the attitude gains apply unscaled, see [Scheduling on dynamic pressure](#scheduling-on-dynamic-pressure).
- `AIRFRAME_CANARD_ROLL_POS_DEG`: roll position φ_i of canard i (J4 CH(2+i)), degrees from +X_b toward +Y_b. `att_ctrl_config_default` reads it into the attitude-controller config, which passes it to the mixer (`control/mixer_x.c`); the host simulator places the canards from it.
- `AIRFRAME_CANARD_SERVO_SIGN`: per-channel servo direction that makes δ_i > 0 a positive roll moment, the convention of `docs/aero_format.md`. A wrong entry turns that canard against every command. Both arrays hold placeholders until measured with `docs/bench/servo_bench.md`; the airframe does not fly before that test.

## Control loop rate

`CONTROL_TICK_MS` in `Core/Inc/utils/control_rate.h` is the single statement of the loop rate. The flight task derives its tick period from it, the estimator and the roll and attitude controllers default `dt_s` to it, and the host tests integrate their plants on it. Every rate-dependent count (flight-task loop intervals, tick-denominated debounces in `flight_sm`, `roll_ctrl` and `att_ctrl`) goes through `SEC_TO_TICKS` / `HZ_TO_TICKS`; a bare tick literal would be silently rescaled by a rate change.

The period, not the rate, is primary. The loop wakes on `osDelayUntil` against a 1 kHz FreeRTOS tick, so only whole-millisecond periods are schedulable, and `dt` must be the period actually slept. A rate chosen independently could be one the scheduler rounds away, leaving `dt` describing a loop that does not exist.

## Arming

### Arming trigger

The canard lock opens at launch detection, on entry to ACCELERATION, and closes in STANDBY. The servos sit at neutral until the controller arms, so an open lock on a false launch moves nothing, and the return to STANDBY closes it again.

The controller arms on the first tick in ACCELERATION or FREE_FLIGHT that meets all of:

- the flight state machine has confirmed the launch (`flight_sm_t.launch_confirmed`, set `AIRFRAME_LAUNCH_CONFIRM_S` after launch detection when the launch is not undone);
- the lock has been open for `lock_travel_ticks`;
- the barometric datum is set;
- barometric AGL is at or above the [altitude floor](#altitude-floor).

The pitch-over is flown during the motor burn, so every tick of delay comes out of the powered phase. Launch confirmation is the trigger: it already requires a debounced launch detection that the barometer and IMU climb check did not undo, a far stronger statement about not being on the pad than any altitude threshold. On the nominal rocket it comes about 1.0 s after ignition at 31 m; the lock has been open for that whole second, and the floor was crossed at about 0.7 s, so neither delays arming.

Arming is one-way per flight. Dropping back to disarmed would clear the whole controller state and restart the maneuver from wherever the airframe then points. Leaving ACCELERATION and FREE_FLIGHT, which after a confirmed launch means entering FALLING, disarms permanently. Altitude is not consulted for disarming: a barometric error through the floor would end control for the rest of the flight.

### Altitude floor

Altitude is only a ground interlock. Launch confirmation passes on IMU evidence alone, so a sustained accelerometer error on the pad can confirm a launch that never happened; the barometric floor does not depend on the IMU and keeps the controller disarmed on the ground. It is not a trigger and must not be tuned like one.

The input is raw barometric AGL on a vehicle at tens of metres per second, where port and boundary-layer effects bias the reading and the sensor lags. The floor sits under the launch-confirmation altitude minus the worst credible baro error, so it does not delay arming in a real flight, while staying far above anything the pad can produce.

## Flight state machine

### Baro velocity

`flight_sm` differences barometric altitude over a fixed minimum span (`baro_vel_min_span_s`), not over every publish interval, then low-passes the result with time constant `baro_vel_tau_s`; the per-sample filter coefficient is derived from the measured interval, so the response does not depend on the baro cadence.

Differencing altitude over a span S gives velocity noise sigma_h * sqrt(2) / S, so the span sets the SNR, and the low-pass recovers only sqrt(S / tau) of what a short span throws away. The MS5611 at OSR 4096 resolves about 1.2 Pa RMS (about 0.1 m); over 0.05 s with tau 0.34 s that leaves roughly 1 m/s of noise on vz, already the width of the -1.0 m/s apogee gate. Differencing across every publish would scale that by sqrt(0.05 / dt) and drown the gate; compensating with tau alone would need tau near 2 s, slower than the altitude-drop term the apogee gate is ANDed with. So the span is fixed and the publish rate is free to change.

The low-pass has no path back out of NaN, and `baro_vel_z` feeds the only exits from FREE_FLIGHT and FALLING, so non-finite samples and intervals are rejected before they reach it.

## Roll controller

### Roll gain tuning

The gains were tuned in the host simulator (`test/host/sim_roll.c`) against the previous airframe, with Monte Carlo dispersion of +-50 % on the roll-damping derivative C_lp, the canard roll-control derivative C_ld and the roll inertia I_xx.

They sit at the low edge of the passing region, not its middle. The simulator shows no degradation well past `kp_rate` 0.16, which does not mean those gains are safe: the model has no linkage backlash, no structural compliance and no measurement delay, so it cannot reveal an upper stability bound. That bound must come from bench testing, and every gain is provisional until it does. There is no flight data.

### No derivative term

The inner rate loop is PI. Differentiating the raw gyro at the loop rate multiplies sensor noise by 1/dt before the low-pass sees it, and the airframe supplies its own damping through C_lp; in simulation the phase lead bought nothing measurable and cost continuous servo travel through the hold. If bench testing shows the linkage slower than its datasheet implies, reconsider a D term on a filtered rate, not the raw one.

### Rate integrator

A steady aerodynamic trim torque otherwise leaves a standing rate error, and the DAMP->ROTATE settle gate turns that error into a pass/fail on the whole maneuver: a trim exceeding `kp_rate * settle_rate_rads` of equivalent deflection holds the sequencer in DAMP for the entire coast. On Joust 1 a quarter degree of aft-fin misalignment already exceeds that.

- The integrator sits outside the output low-pass: it is already the slow path, and filtering it only adds lag to the term that cancels the trim.
- Integration is conditional (anti-windup). The term exists only to cancel a standing trim. Entering free flight spinning, or recovering from a dropped gyro sample, presents an error tens of times the steady-state one; integrating it drives the accumulator into its clamp, and unwinding it afterwards throws the rate through zero and rings. Accumulation therefore stops while the command sits against the deflection limit and the error would push it further in.
- It is frozen during ROTATE: there the error is dominated by lag behind the moving profile, which is not a disturbance and reverses sign when the profile decelerates. The trim learned in DAMP stays valid across the maneuver.

### Gain scheduling on dynamic pressure

Canard authority is proportional to dynamic pressure qbar, which falls by more than an order of magnitude across the coast (3634 Pa at burnout to about 350 Pa five seconds later on Joust 1), so a fixed gain is right at one instant and wrong at every other. The rate loop is scaled by `qbar_ref / qbar`, holding the loop gain where it was tuned. Both P and I scale, so the integral time does not change with airspeed; the integrator clamp does not scale, since it is a deflection limit.

The scale clamp is required: the ratio diverges as qbar goes to zero, and an unbounded gain near apogee would chase gyro noise into the stops.

A non-positive qbar is the absence of a measurement, not a measurement of zero: scheduling off, scale 1, floor not applied, so a caller without airspeed degrades to the fixed-gain controller rather than to no controller.

### Qbar floor

Below `qbar_floor_pa` the proportional path is dropped and the canards hold only the integrator's trim correction. A standing trim moment and the canard authority opposing it are both proportional to qbar, so the deflection that cancels the trim is the same at every airspeed; going neutral would hand the airframe back to the disturbance for the rest of the coast (on a 2 deg trim, over ten degrees of drift off the target). The proportional path is what is worth dropping: its scheduled gain would spend the last seconds chasing gyro noise it has no authority to act on. The sequencer keeps running so the log still shows which phase ran out.

### Fault debounce and recovery

Sensor faults are overwhelmingly transient: one NaN, one dropped IMU frame, a momentary estimator re-convergence. At the control rate a single-sample latch would turn a 2 ms blip into permanent loss of the maneuver, so ABORT requires `abort_debounce_ticks` consecutive faulted ticks, still negligible against the maneuver duration for a genuine persistent fault.

A data-fault ABORT is not final: the coast is several times longer than the maneuver, so a blip that has passed is no reason to spend the rest of the flight damping. After `recover_debounce_ticks` of healthy data the sequencer resumes the same maneuver (same `q_ref`, same target): `update_theta` first accounts for the rotation made while the estimate was rejected, then the profile is re-aimed from the angle actually reached. `theta_meas` is what post-flight identification reads, and a silently short angle there is worse than a visibly wrong one.

Recovery is much slower than abort. With one shared threshold an estimator dropping out every few ticks walks the sequencer across ABORT and back indefinitely: each recovery restarts the profile from standstill, each abort brakes to zero, the maneuver makes no progress and the servos pay for all of it.

An over-limit roll rate is different in kind: past that threshold the airframe or the sign of the servo channels is wrong, neither of which heals, and a retry would re-enter the same divergence with a running start. It latches for the rest of the armed window. The overspeed flag is sticky across the whole fault run, because the excursion that trips it drives the gyro into full scale, so the run can end on an invalid sample rather than an over-limit one. An overspeed inside an ABORT already entered on a data fault latches it the same way.

### Angle unwrap across faults

`update_theta` accumulates the twist about the roll axis across +-pi wraps. Callers must skip it on a rejected quaternion: NaN is absorbing there (it reaches `theta_meas` and `theta_prev_wrapped`, and within an armed window only the DAMP->ROTATE edge reassigns either), and `clampf` does not stop it because both comparisons are false on NaN.

Skipping freezes `theta_prev_wrapped` for the duration of the fault. Before the debounce expires the gap is at most `abort_debounce_ticks - 1` ticks; afterwards the sequencer is in ABORT until recovery, which is why the resume path unwraps explicitly before re-aiming the profile. The unwrap mistracks only if more than pi accumulates across the gap, and ABORT spends that whole window damping the rate toward zero.

## Attitude controller

`control/att_ctrl.c` flies the pitch-over during the motor burn: it holds the body axis vertical, tilts it by `tilt_angle_rad` toward a world-horizontal direction, holds the tilt, and from burnout returns to vertical until disarmed. Three body-axis rate loops drive all four canards through the X-layout mixer (`control/mixer_x.c`). Canard deflections follow `docs/aero_format.md`: δ_i > 0 is a positive roll moment.

### Maneuver sequence

The setpoint is a tilt vector (`control/tilt_setpoint.h`): world horizontal, pointing where the nose leans, its magnitude the angle of body +Z from world up. Every setpoint move is a straight path from the current setpoint, profiled by a trapezoid (`tilt_max_rate_rads`, `tilt_max_accel_rads2`) that starts from rest.

| Phase | Entered | Setpoint target |
|---|---|---|
| VERTICAL | first armed tick | vertical |
| TILT | `armed_time_s` reaches `vertical_time_s` | `tilt_angle_rad` along `dir_w` |
| HOLD | the TILT path is complete | unchanged |
| RETURN | `burnout` in VERTICAL, TILT or HOLD | vertical, until disarmed |
| ABORT | data fault, see [Data-fault abort and resume](#data-fault-abort-and-resume) | frozen |

On the first armed tick the setpoint starts at the measured body axis, so arming on a tilted rail or after weathercocking commands no step. Burnout retargets from the current setpoint, so a motor that burns out mid-tilt turns back without a jump. A non-finite or zero `dir_w` is no maneuver direction: the TILT target is vertical.

With the nominal values the tilt is a 0.5 s triangle profile (10 deg at 40 deg/s peak, 160 deg/s²) starting 0.25 s after arming. On the nominal rocket arming comes about 1.0 s after ignition, so the tilt runs from about 1.25 s to 1.75 s and HOLD lasts until burnout at 3.5 s.

### Tilt outer loop

The tilt error is the rotation that turns the body axis z_w = q·(0, 0, 1) onto the setpoint axis a_w: about e_w = z_w × a_w, by atan2(|e_w|, z_w·a_w). Resolved in body axes, the X and Y components of its direction set the pitch and yaw rate setpoints, of magnitude `kp_att` times the angle with the vector norm clamped to `rate_limit_rads`. The roll-rate setpoint is zero; the roll angle is not controlled. The loop is proportional on the tilt error only. The axis-angle form has no singularity at vertical and does not depend on the roll angle.

### Rate loops and integrator

Each body axis, X (pitch), Y (yaw) and Z (roll), runs a PI loop on its rate. The proportional term passes a first-order low-pass (`target_lpf_alpha`); the integrator is added after it. The three commands go to the mixer, which scales all four canards by one factor when one would exceed `max_deflection_rad`, keeping the direction of the commanded moment. Each canard is then slew-limited.

There is no derivative term: differentiating the raw gyro at the loop rate multiplies sensor noise by 1/dt, and the airframe supplies its own rate damping.

The integrator cancels standing trim moments: fin misalignment in roll, thrust misalignment and asymmetric drag in pitch and yaw. It sits outside the low-pass, which would only add lag to the slow path. Its clamp `rate_int_limit_rad` is a deflection, per axis. Integration on an axis stops while the mixer scaled the previous tick's output down and that axis's error has the sign of its command: the canards are at the limit, and accumulating further would only have to unwind later. An error that unwinds the command still integrates.

### Scheduling on dynamic pressure

Canard authority is proportional to dynamic pressure qbar. On the nominal rocket qbar runs from about 2.5 kPa at arming to 25.8 kPa at burnout and falls to `qbar_floor_pa` before apogee. Both gains of every rate loop are multiplied by `qbar_ref_pa / qbar`, clamped to [`gain_scale_min`, `gain_scale_max`] = [0.5, 50], a range of 100×. `qbar_ref_pa` is the nominal burnout value: the scale is about 10 at arming and 1 at burnout, and reaches its upper clamp at 517 Pa late in the coast. P and I scale together, so the integral time does not change with airspeed; the integrator clamp is a deflection limit and does not scale.

The upper clamp is required: the ratio diverges as qbar goes to zero, and an unbounded gain would chase gyro noise into the stops.

A non-positive or non-finite qbar is the absence of a measurement: scale 1, floor not applied, so a caller without airspeed gets the fixed-gain controller.

### Low dynamic pressure hold

Below `qbar_floor_pa` the proportional paths are dropped and the mixer receives the three integrators, held at their last values. A standing trim moment and the canard authority opposing it both scale with qbar, so the deflection that cancels the trim is the same at every airspeed; the proportional paths at the clamped gain would act on gyro noise with no authority behind them. The sequencer keeps running.

### Data-fault abort and resume

A data fault is a rejected quaternion (`q_valid` false or a non-finite component), a non-finite gyro sample or a stale gyro. ABORT requires `abort_debounce_ticks` consecutive faulted ticks (16 ms), so a single dropped sample or estimator blip does not end the maneuver. Before the debounce expires, a faulted tick keeps the previous rate setpoint when the quaternion is bad, and keeps the previous canard command, with the integrators untouched, when the gyro is bad.

In ABORT the canards slew to neutral and the integrators are held. After `recover_debounce_ticks` (250 ms) of consecutive healthy ticks the controller returns to the phase it left, with the setpoint restarted at the measured body axis and moving toward that phase's target, so drift during the fault is not a step on resume. Recovery is much slower than abort, so an intermittent fault cannot cycle the controller through ABORT. Burnout during ABORT makes RETURN the phase to resume. `armed_time_s` keeps counting through ABORT.

Angular rate and attitude are not checked: there is no abort on either. The sign chain from rate error to canard moment is tested by `test/host/sim/test_mixer_plant.c`, which composes the mixer with the simulator plant, and the servo signs are measured with `docs/bench/servo_bench.md`.

## Attitude estimator

### Accel corrections are gated by flight phase

During powered flight and coast the accelerometer measures thrust and drag, not gravity. On the previous airframe coast drag reads a few tenths of a g pointing aft; levelling against it drives the estimate toward inverted, and the roll maneuver reads its angle from the same quaternion. A gravity-magnitude window cannot tell gravity from drag (a decelerating airframe can read about 1 g, and the margin moves with mass and drag coefficient), so the flight phase (`corrections_inhibited`) gates both the accel and mag corrections; the magnitude window remains only as a check against a faulty sensor.

### Attitude recovery after an IMU stall

Gravity seeding reads the accelerometer as gravity, so it is gated with the corrections: an IMU stall that clears mid-coast would otherwise rebuild the attitude from the drag vector and call it valid. With nothing to rebuild from in flight, validity instead returns on the quaternion already held. A stall stops the quaternion being advanced; it does not corrupt it, and the cost is the drift accumulated over the stall. The alternative is unrecoverable loss of attitude for the rest of the flight, which the roll controller cannot handle at all.

## Flight task

### Standby drift reset ordering

On the pad the flight task periodically resets the attitude estimator to discard accumulated drift. The reset runs after the log and telemetry blocks of the same tick. `STANDBY_RESET_INTERVAL` is a whole multiple of both cadences, so resetting first would make every reset-tick log row show zeroed velocity/position and an identity attitude, losing the one sample per period that records how much drift was discarded. The reset is safe at that point because `flight_sm` reads only `az_mps2` in STANDBY and the reset leaves `acc_original` untouched.

## Memory and DMA

The D-cache is off, so DMA buffers (`.dma_buf`: GNSS RX ring, FatFs windows, SD write buffer) need no cache maintenance. Enabling the D-cache requires a non-cacheable MPU region over `.dma_buf`.

## IMU (IIM-42653)

### IMU UI filter bandwidth

The control loop samples the data registers at 500 Hz, so anything above 250 Hz aliases. With the 2nd-order UI filter at ODR 1 kHz (datasheet filter table):

| Setting | 3 dB corner | Noise bandwidth | Group delay |
|---|---|---|---|
| ODR/4 | 230.7 Hz (at Nyquist) | 223.7 Hz | 2.1 ms |
| ODR/8 | 117.5 Hz | 122.7 Hz | 3.2 ms |

ODR/8 is used for both gyro and accel. It adds 1.1 ms of phase lag in the roll loop on top of the 2 ms sample-and-hold; any rate-loop retune must budget for it.

## Servos (SRT T75 HV)

### Servo slew limit

`slew_us_per_ms = 4.17` comes from the datasheet speed of 0.16 s/60 deg at 6 V (the lowest rated supply), i.e. 375 deg/s, times 11.111 us/deg. Two caveats:

- The datasheet figure is no-load. Under hinge moment the horn moves slower, so the limiter stops binding.
- `servo_t75_slew_step` rounds into `uint16_t` on every call. At a 2 ms tick the 8.34 us step truncates to 8 us, so the achieved rate is 4.00 us/ms (360 deg/s), not 4.17.

## Aerodynamic model

### Canard–tail interaction

`tools/aero` computes each fin set in isolation (Barrowman 1967). The effect of the canard wake on the tail fins is not modelled:

- **Pitch and yaw.** The change in tail normal force caused by deflected canards has no separate term. It is covered by the Monte Carlo spread of canard effectiveness, ×0.5 to ×2.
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

### Roll simulator plant model

`test/host/sim_roll.c` is a 1-DOF roll model of the coast phase, linked against the production `roll_ctrl.c`. Its default parameters describe the previous airframe (Joust 1 on a K353 motor): burnout at 3.04 s, 148 m and 77.6 m/s; apogee at 10.32 s. The run covers burnout to apogee (7.28 s).

- **Aero coefficients.** `C_ld` and `C_lp` come from Barrowman, which models each fin set in isolation. The canard wake over the aft fins opposes the commanded roll and is in neither number, so `C_ld` is an upper bound. The Monte Carlo mode perturbs `C_ld`, `C_lp` and `I_xx` by +-50% and the trim by +-2 deg.
- **Airspeed.** Coast deceleration is gravity plus quadratic drag (`k_drag`) fitted to the trajectory. Dynamic pressure, and with it the plant gain, falls by more than an order of magnitude between burnout and apogee.
- **Trim.** A standing roll moment from fin misalignment, expressed as the canard deflection that cancels it; 0.25 deg of aft-fin misalignment is about 2 deg of canard on this airframe. It is applied as a moment on the airframe, independent of canard state.
- **Servo.** The electronics slew-limit an internal setpoint and the horn follows it with first-order lag. Slew is 375 deg/s at the horn (T75 at 6 V), assuming a 1:1 linkage.
- **Hold window.** The hold error is measured from 4.0 s to 5.5 s: after the maneuver completes and before dynamic pressure falls below the controller's floor (about 6 s). Below the floor the airframe coasts at whatever angle it reached.
- **Acceptance.** Every scenario and every Monte Carlo run must complete within 3 s of ROTATE entry without aborting, with overshoot under 2.0 deg and hold error under 1.2 deg.
- **Not modelled.** Linkage backlash, structural compliance and measurement delay. The simulator therefore shows no upper stability bound on the gains.
- **Baro.** `roll_ctrl` has no baro input; a baro failure acts through the arming gate, covered in `test/host/test_arming.c` and `test/host/test_flight_sm.c`.
