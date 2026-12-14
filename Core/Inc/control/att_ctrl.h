/* 3-axis attitude controller: pitch-over sequencer, tilt outer loop, per-axis rate PI, X-layout mixer. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "control/mixer_x.h"
#include "control/tilt_setpoint.h"
#include "utils/quat.h"

typedef enum
{
    ATT_CTRL_IDLE      = 0, /* disarmed */
    ATT_CTRL_VERTICAL  = 1, /* setpoint to vertical */
    ATT_CTRL_TILT      = 2, /* setpoint to tilt_angle_rad along dir_w */
    ATT_CTRL_HOLD      = 3, /* tilt held until burnout */
    ATT_CTRL_RETURN    = 4, /* setpoint back to vertical until disarmed */
    ATT_CTRL_ABORT     = 5, /* logged in place of the phase while the data-fault abort holds */
    ATT_CTRL_ROLL_HOLD = 6, /* before arming: roll rate held at zero, pitch and yaw neutral */
} att_ctrl_phase_t;         /* logged, do not renumber */

/* What the arming gate lets the controller drive. */
typedef enum
{
    ATT_CTRL_MODE_OFF,       /* canards neutral, state cleared */
    ATT_CTRL_MODE_ROLL_HOLD, /* docs/design.md#roll-hold-before-arming; the roll integrator carries into arming */
    ATT_CTRL_MODE_ARMED,     /* the full maneuver; one-way per flight, unenforced here */
} att_ctrl_mode_t;

/* Short printable name of a phase; "UNKNOWN" for out-of-range values. */
const char *att_ctrl_phase_name(att_ctrl_phase_t p);

typedef struct att_ctrl att_ctrl_t;

/* The phase to log and display: ABORT while the data-fault abort holds, the phase otherwise. */
att_ctrl_phase_t att_ctrl_reported_phase(const att_ctrl_t *c);

typedef struct
{
    float dt_s; /* tick period; must be finite and > 0, unchecked */

    /* maneuver: docs/design.md#maneuver-sequence */
    float vertical_time_s; /* armed time before the pitch-over starts */
    float tilt_angle_rad;
    float tilt_max_rate_rads; /* setpoint path trapezoid */
    float tilt_max_accel_rads2;

    /* outer loop: docs/design.md#tilt-outer-loop */
    float kp_att;          /* rate setpoint per tilt error, [1/s] */
    float rate_limit_rads; /* norm clamp of the pitch/yaw rate setpoint */

    /* rate loops, per body axis X (pitch), Y (yaw), Z (roll): docs/design.md#rate-loops-and-integrator */
    float kp_rate[3];         /* [rad per rad/s] */
    float ki_rate[3];         /* [rad per (rad/s * s)] */
    float rate_int_limit_rad; /* per-axis integrator clamp, deflection units */
    /* Gains scaled by qbar_ref/qbar, clamped: docs/design.md#scheduling-on-dynamic-pressure */
    float qbar_ref_pa;
    float gain_scale_min, gain_scale_max;
    float
        qbar_floor_pa; /* below: P paths dropped, integrators held (docs/design.md#low-dynamic-pressure-hold) */
    float max_deflection_rad;   /* canard hard limit, enforced by the mixer */
    float deflection_slew_rads; /* per-canard slew limit */

    uint16_t
        abort_debounce_ticks; /* consecutive faulted ticks before the abort; att_ctrl_init clamps 0 up to 1 */
    uint16_t recover_debounce_ticks; /* consecutive healthy ticks before the abort clears */

    float canard_roll_pos_rad[CANARD_COUNT]; /* phi_i of canard i, from +X_b toward +Y_b */
} att_ctrl_config_t;

att_ctrl_config_t att_ctrl_config_default(void);

typedef struct
{
    quat_t q;        /* attitude, body -> world */
    bool q_valid;    /* estimator gravity-init complete */
    float rate_b[3]; /* body gyro, rad/s */
    bool rate_fresh; /* rate_b measured this tick; false holds the canards */
    /* Dynamic pressure, Pa. <= 0 or non-finite means none: scale 1, no floor. */
    float qbar_pa;
    att_ctrl_mode_t mode; /* from the arming gate */
    bool burnout;
    /* Latched maneuver direction, world horizontal; normalised here. Non-finite or zero: tilt target vertical. */
    float dir_w[2];
} att_ctrl_input_t;

struct att_ctrl
{
    att_ctrl_config_t cfg;
    att_ctrl_phase_t phase; /* never ATT_CTRL_ABORT */
    bool aborted;           /* data fault: canards to neutral while the phases run on */

    tilt_sp_t sp;       /* tilt setpoint */
    float tilt_meas[2]; /* measured tilt vector, last good quaternion */
    float rate_sp[3];   /* outer-loop output, post-clamp, rad/s */

    float integ[3];              /* rate integrators, deflection units */
    float fin_cmd[CANARD_COUNT]; /* slew-limited canard deflections, rad */
    float mix_scale;             /* mixer scale of the last mixed tick (1 = unsaturated) */
    float gain_scale;            /* applied rate-loop multiplier */
    bool below_qbar_floor;       /* P paths dropped, integrators held */

    uint32_t armed_ticks;   /* since the arming tick, aborted ticks included */
    uint16_t abort_count;   /* consecutive faulted ticks, saturating at abort_debounce_ticks */
    uint16_t recover_count; /* consecutive healthy ticks while aborted */
};

void att_ctrl_init(att_ctrl_t *c, const att_ctrl_config_t *cfg);

/* One control tick of cfg.dt_s; writes canard deflections [rad], delta_i > 0 a positive roll moment. */
void att_ctrl_step(att_ctrl_t *c, const att_ctrl_input_t *in, float fin_out_rad[CANARD_COUNT]);
