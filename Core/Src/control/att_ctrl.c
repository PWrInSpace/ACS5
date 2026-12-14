#include "control/att_ctrl.h"
#include "config/airframe.h"
#include "control/axes.h"
#include "control/mixer_x.h"
#include "utils/control_rate.h"
#include "utils/mathx.h"

#include <math.h>

const char *att_ctrl_phase_name(att_ctrl_phase_t p)
{
    switch (p) {
        case ATT_CTRL_IDLE:      return "IDLE";
        case ATT_CTRL_VERTICAL:  return "VERTICAL";
        case ATT_CTRL_TILT:      return "TILT";
        case ATT_CTRL_HOLD:      return "HOLD";
        case ATT_CTRL_RETURN:    return "RETURN";
        case ATT_CTRL_ABORT:     return "ABORT";
        case ATT_CTRL_ROLL_HOLD: return "ROLL_HOLD";
        default:                 return "UNKNOWN";
    }
}

att_ctrl_config_t att_ctrl_config_default(void)
{
    static const float pos_deg[CANARD_COUNT] = AIRFRAME_CANARD_ROLL_POS_DEG;
    att_ctrl_config_t c                      = {
                             .dt_s                   = CONTROL_DT_S,
                             .vertical_time_s        = AIRFRAME_VERTICAL_TIME_S,
                             .tilt_angle_rad         = AIRFRAME_TILT_ANGLE_DEG * DEG2RAD,
                             .tilt_max_rate_rads     = AIRFRAME_TILT_MAX_RATE_DEGS * DEG2RAD,
                             .tilt_max_accel_rads2   = AIRFRAME_TILT_MAX_ACCEL_DEGS2 * DEG2RAD,
                             .kp_att                 = AIRFRAME_ATT_KP,
                             .rate_limit_rads        = AIRFRAME_ATT_RATE_LIMIT_DEGS * DEG2RAD,
                             .kp_rate                = {AIRFRAME_RATE_KP_PY, AIRFRAME_RATE_KP_PY, AIRFRAME_RATE_KP_ROLL},
                             .ki_rate                = {AIRFRAME_RATE_KI_PY, AIRFRAME_RATE_KI_PY, AIRFRAME_RATE_KI_ROLL},
                             .rate_int_limit_rad     = AIRFRAME_RATE_INT_LIMIT_DEG * DEG2RAD,
                             .qbar_ref_pa            = AIRFRAME_ATT_QBAR_REF_PA,
                             .gain_scale_min         = AIRFRAME_GAIN_SCALE_MIN,
                             .gain_scale_max         = AIRFRAME_GAIN_SCALE_MAX,
                             .qbar_floor_pa          = AIRFRAME_QBAR_FLOOR_PA,
                             .max_deflection_rad     = AIRFRAME_MAX_DEFLECTION_DEG * DEG2RAD,
                             .deflection_slew_rads   = AIRFRAME_CANARD_SLEW_DEGS * DEG2RAD,
                             .abort_debounce_ticks   = (uint16_t)SEC_TO_TICKS(AIRFRAME_ABORT_DEBOUNCE_S),
                             .recover_debounce_ticks = (uint16_t)SEC_TO_TICKS(AIRFRAME_RECOVER_DEBOUNCE_S),
    };
    for (int i = 0; i < CANARD_COUNT; i++) c.canard_roll_pos_rad[i] = pos_deg[i] * DEG2RAD;
    return c;
}

/* Clears every state field and keeps cfg. */
static void att_ctrl_reset_state(att_ctrl_t *c)
{
    const att_ctrl_config_t cfg = c->cfg;
    *c                          = (att_ctrl_t){.cfg = cfg, .mix_scale = 1.0f, .gain_scale = 1.0f};
}

void att_ctrl_init(att_ctrl_t *c, const att_ctrl_config_t *cfg)
{
    c->cfg = *cfg;
    /* 0 would make the debounce compare false before the counter moves, disabling every abort path. */
    if (c->cfg.abort_debounce_ticks == 0) c->cfg.abort_debounce_ticks = 1;
    att_ctrl_reset_state(c);
}

/* Setpoint target of a phase: tilt_angle_rad along dir_w in TILT and HOLD, vertical otherwise or without a direction. */
static void phase_target(const att_ctrl_t *c, att_ctrl_phase_t phase, const float dir_w[2], float out[2])
{
    out[0] = out[1] = 0.0f;
    if (phase != ATT_CTRL_TILT && phase != ATT_CTRL_HOLD) return;
    if (!isfinite(dir_w[0]) || !isfinite(dir_w[1])) return;
    const float n = hypotf(dir_w[0], dir_w[1]);
    if (!(n > 0.0f)) return;
    out[0] = c->cfg.tilt_angle_rad * dir_w[0] / n;
    out[1] = c->cfg.tilt_angle_rad * dir_w[1] / n;
}

/* Enters phase with a setpoint path from the current setpoint to that phase's target. */
static void enter_phase(att_ctrl_t *c, att_ctrl_phase_t phase, const float dir_w[2])
{
    float target[2];
    phase_target(c, phase, dir_w, target);
    tilt_sp_goto(&c->sp, target, c->cfg.tilt_max_rate_rads, c->cfg.tilt_max_accel_rads2);
    c->phase = phase;
}

/* Debounced data-fault abort and resume: docs/design.md#data-fault-abort-and-resume */
static void update_faults(att_ctrl_t *c, bool healthy, const float dir_w[2])
{
    const att_ctrl_config_t *k = &c->cfg;
    if (!healthy) {
        c->recover_count = 0;
        if (c->abort_count < k->abort_debounce_ticks) c->abort_count++;
        if (c->abort_count >= k->abort_debounce_ticks && c->phase != ATT_CTRL_ABORT) {
            c->resume_phase = c->phase;
            c->phase        = ATT_CTRL_ABORT;
        }
        return;
    }
    c->abort_count = 0;
    if (c->phase == ATT_CTRL_ABORT && ++c->recover_count >= k->recover_debounce_ticks) {
        c->recover_count = 0;
        tilt_sp_init(&c->sp, c->tilt_meas);
        enter_phase(c, c->resume_phase, dir_w);
    }
}

/* Phase transitions and the setpoint step: docs/design.md#maneuver-sequence */
static void run_sequencer(att_ctrl_t *c, const att_ctrl_input_t *in)
{
    const att_ctrl_config_t *k = &c->cfg;
    if (c->phase == ATT_CTRL_ABORT) {
        if (in->burnout) c->resume_phase = ATT_CTRL_RETURN;
        return;
    }
    if (in->burnout && c->phase != ATT_CTRL_RETURN) {
        enter_phase(c, ATT_CTRL_RETURN, in->dir_w);
    } else if (c->phase == ATT_CTRL_VERTICAL &&
               c->armed_ticks >= (uint32_t)lroundf(k->vertical_time_s / k->dt_s)) {
        enter_phase(c, ATT_CTRL_TILT, in->dir_w);
    }
    tilt_sp_step(&c->sp, k->dt_s);
    if (c->phase == ATT_CTRL_TILT && tilt_sp_done(&c->sp)) c->phase = ATT_CTRL_HOLD;
}

/* Pitch/yaw rate setpoint from the rotation of the body axis z_w onto the setpoint axis: docs/design.md#tilt-outer-loop */
static void outer_loop(att_ctrl_t *c, quat_t q, const float z_w[3])
{
    float a_w[3], e_w[3], e_b[3];
    tilt_axis_from_vec(c->sp.s, a_w);
    vec3_cross(z_w, a_w, e_w);
    const float angle = atan2f(vec3_norm(e_w), vec3_dot(z_w, a_w));
    quat_rotate(quat_conj(q), e_w, e_b);

    c->rate_sp[0] = c->rate_sp[1] = c->rate_sp[2] = 0.0f;
    const float n                                 = hypotf(e_b[0], e_b[1]);
    if (n > 0.0f) {
        const float w = fminf(c->cfg.kp_att * angle, c->cfg.rate_limit_rads);
        c->rate_sp[0] = w * e_b[0] / n;
        c->rate_sp[1] = w * e_b[1] / n;
    }
}

/* Gain scale qbar_ref/qbar, clamped; unknown qbar: scale 1, no floor. docs/design.md#scheduling-on-dynamic-pressure */
static void update_gain_schedule(att_ctrl_t *c, float qbar_pa)
{
    const att_ctrl_config_t *k = &c->cfg;
    const bool known           = isfinite(qbar_pa) && qbar_pa > 0.0f;
    c->gain_scale = known ? clampf(k->qbar_ref_pa / qbar_pa, k->gain_scale_min, k->gain_scale_max) : 1.0f;
    c->below_qbar_floor = known && qbar_pa < k->qbar_floor_pa;
}

/* Per-axis PI, the integrator conditional on mixer saturation; roll_only commands nothing in pitch and yaw.
   docs/design.md#rate-loops-and-integrator */
static void rate_loops(att_ctrl_t *c, const float rate_b[3], bool roll_only, float u[3])
{
    const att_ctrl_config_t *k = &c->cfg;
    for (int a = 0; a < 3; a++) {
        if (roll_only && a != BODY_AXIS_ROLL) {
            u[a] = 0.0f;
            continue;
        }
        const float err   = c->rate_sp[a] - rate_b[a];
        const float p     = k->kp_rate[a] * c->gain_scale * err;
        const bool deeper = c->mix_scale < 1.0f && err * (p + c->integ[a]) > 0.0f;
        if (!deeper)
            c->integ[a] = clampf(c->integ[a] + k->ki_rate[a] * c->gain_scale * err * k->dt_s,
                                 -k->rate_int_limit_rad, k->rate_int_limit_rad);
        u[a] = p + c->integ[a];
    }
}

/* Moves each canard toward target by at most one slew step. */
static void slew_fins(att_ctrl_t *c, const float target[CANARD_COUNT])
{
    const float max_step = c->cfg.deflection_slew_rads * c->cfg.dt_s;
    for (int i = 0; i < CANARD_COUNT; i++)
        c->fin_cmd[i] += clampf(target[i] - c->fin_cmd[i], -max_step, max_step);
}

/* Enters ROLL_HOLD from IDLE and VERTICAL from either on the arming tick; counts armed ticks after it. */
static void follow_mode(att_ctrl_t *c, att_ctrl_mode_t mode, const float dir_w[2])
{
    const bool pre_arm = c->phase == ATT_CTRL_IDLE || c->phase == ATT_CTRL_ROLL_HOLD;
    if (mode == ATT_CTRL_MODE_ROLL_HOLD) {
        if (c->phase == ATT_CTRL_IDLE) c->phase = ATT_CTRL_ROLL_HOLD;
        return;
    }
    if (pre_arm) {
        /* From the measured axis, so arming tilted is not a step: tilt_meas is {0,0} without a good q. */
        tilt_sp_init(&c->sp, c->tilt_meas);
        enter_phase(c, ATT_CTRL_VERTICAL, dir_w);
    } else if (c->phase == ATT_CTRL_ABORT && c->resume_phase == ATT_CTRL_ROLL_HOLD) {
        c->resume_phase = ATT_CTRL_VERTICAL;
    } else {
        c->armed_ticks++;
    }
}

/* Canard targets of the current phase. */
static void control_targets(att_ctrl_t *c, const att_ctrl_input_t *in, bool att_ok, bool gyro_ok,
                            const float z_w[3], float target[CANARD_COUNT])
{
    const att_ctrl_config_t *k = &c->cfg;
    if (c->phase == ATT_CTRL_ABORT) {
        c->rate_sp[0] = c->rate_sp[1] = c->rate_sp[2] = 0.0f;
        for (int i = 0; i < CANARD_COUNT; i++) target[i] = 0.0f;
        c->mix_scale = 1.0f;
        return;
    }
    const bool roll_only = c->phase == ATT_CTRL_ROLL_HOLD;
    if (roll_only)
        c->rate_sp[0] = c->rate_sp[1] = c->rate_sp[2] = 0.0f;
    else if (att_ok) /* a rejected q keeps the last rate setpoint until the debounce expires */
        outer_loop(c, in->q, z_w);

    if (c->below_qbar_floor) {
        /* Trim only: docs/design.md#low-dynamic-pressure-hold */
        c->mix_scale = mixer_x(c->integ, k->canard_roll_pos_rad, k->max_deflection_rad, target);
    } else if (gyro_ok) {
        float u[3];
        rate_loops(c, in->rate_b, roll_only, u);
        c->mix_scale = mixer_x(u, k->canard_roll_pos_rad, k->max_deflection_rad, target);
    } else {
        /* No rate sample: hold the command rather than integrate a guessed rate. */
        for (int i = 0; i < CANARD_COUNT; i++) target[i] = c->fin_cmd[i];
    }
}

void att_ctrl_step(att_ctrl_t *c, const att_ctrl_input_t *in, float fin_out_rad[CANARD_COUNT])
{
    if (in->mode == ATT_CTRL_MODE_OFF) {
        att_ctrl_reset_state(c);
        for (int i = 0; i < CANARD_COUNT; i++) fin_out_rad[i] = 0.0f;
        return;
    }

    const bool armed  = in->mode == ATT_CTRL_MODE_ARMED;
    const bool att_ok = in->q_valid && quat_finite(in->q);
    const bool gyro_ok =
        in->rate_fresh && isfinite(in->rate_b[0]) && isfinite(in->rate_b[1]) && isfinite(in->rate_b[2]);

    static const float z_b[3] = {0.0f, 0.0f, 1.0f};
    float z_w[3]              = {0.0f, 0.0f, 1.0f};
    if (att_ok) {
        quat_rotate(in->q, z_b, z_w);
        tilt_vec_from_axis(z_w, c->tilt_meas);
    }

    update_gain_schedule(c, in->qbar_pa);
    follow_mode(c, in->mode, in->dir_w);
    /* Roll hold needs only the gyro. */
    update_faults(c, gyro_ok && (att_ok || !armed), in->dir_w);
    if (armed) run_sequencer(c, in);

    float target[CANARD_COUNT];
    control_targets(c, in, att_ok, gyro_ok, z_w, target);
    slew_fins(c, target);
    for (int i = 0; i < CANARD_COUNT; i++) fin_out_rad[i] = c->fin_cmd[i];
}
