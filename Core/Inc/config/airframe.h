/* Airframe-dependent defaults: the parameters to update for a new airframe
 * (current values: nominal rocket tools/aero/rockets/nominal.toml, K360). */
#pragma once

#include "utils/mathx.h"

/* Derivation of each value: docs/design.md#airframe-parameters */

/* Arming (flight/arming.c) */
#define AIRFRAME_CANARD_LOCK_TRAVEL_S      0.5f        /* canard lock clears this long after it is commanded open */
#define AIRFRAME_ARM_MIN_ALTITUDE_M        15.0f       /* AGL ground interlock; launch is confirmed at about 31 m */

/* Flight state machine (flight/flight_sm.c) */
#define AIRFRAME_MAX_COAST_S               25.0f       /* nominal coast is 14.3 s */
#define AIRFRAME_LAUNCH_CONFIRM_S          1.0f
#define AIRFRAME_LAUNCH_CONFIRM_BARO_M     10.0f
#define AIRFRAME_LAUNCH_CONFIRM_IMU_M      1.5f

/* Roll controller (control/roll_ctrl.c); gains tuned on Joust 1, K353 */
#define AIRFRAME_ROLL_PROFILE_MAX_RATE_RADS   (105.0f * DEG2RAD)
#define AIRFRAME_ROLL_PROFILE_MAX_ACCEL_RADS2 (210.0f * DEG2RAD)
#define AIRFRAME_ROLL_KP_ANGLE             2.5f        /* 1/s */
#define AIRFRAME_ROLL_KP_RATE              0.10f
#define AIRFRAME_ROLL_KI_RATE              0.10f       /* integral time KP/KI = 1 s; retune together */
#define AIRFRAME_ROLL_RATE_INT_LIMIT_RAD   (10.0f * DEG2RAD) /* must exceed the worst credible trim */
#define AIRFRAME_QBAR_REF_PA               3634.0f     /* Joust 1 burnout dynamic pressure, the gains' tuning point */
#define AIRFRAME_QBAR_FLOOR_PA             150.0f      /* about 17 m/s, 1.7 s before apogee */
#define AIRFRAME_MAX_DEFLECTION_RAD        0.2618f     /* 15 deg canard hard limit */

/* Attitude controller (control/att_ctrl.c); provisional, to be tuned in the 6DOF simulator */
#define AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG 0.0f        /* tilt direction, from +X toward +Y; to world via maneuver_dir_w */
#define AIRFRAME_TILT_ANGLE_DEG            10.0f
#define AIRFRAME_VERTICAL_TIME_S           0.25f       /* vertical hold from arming to the start of the pitch-over */
#define AIRFRAME_TILT_MAX_RATE_DEGS        40.0f
#define AIRFRAME_TILT_MAX_ACCEL_DEGS2      160.0f
#define AIRFRAME_ATT_KP                    4.0f        /* 1/s */
#define AIRFRAME_RATE_KP_PY                0.05f       /* pitch and yaw (body X, Y) */
#define AIRFRAME_RATE_KI_PY                0.05f       /* integral time KP/KI = 1 s; retune together */
#define AIRFRAME_RATE_KP_ROLL              0.10f
#define AIRFRAME_RATE_KI_ROLL              0.10f       /* integral time KP/KI = 1 s; retune together */
#define AIRFRAME_RATE_INT_LIMIT_RAD        (10.0f * DEG2RAD)
#define AIRFRAME_ATT_QBAR_REF_PA           25828.0f    /* nominal burnout dynamic pressure, the gains' tuning point */

/* Canards; canard i on J4 CH(2+i). Roll positions: read into the att_ctrl config, which passes them to
 * control/mixer_x.c. Servo signs: sensor_drivers/servos/servo_t75.c. */
/* Placeholders: fill in from docs/bench/servo_bench.md; no flight before the servo sign test. */
#define AIRFRAME_CANARD_ROLL_POS_DEG       {45.0f, 135.0f, 225.0f, 315.0f} /* phi_i, deg from +X toward +Y */
#define AIRFRAME_CANARD_SERVO_SIGN         {+1, +1, +1, +1} /* makes delta_i > 0 a positive roll moment */
