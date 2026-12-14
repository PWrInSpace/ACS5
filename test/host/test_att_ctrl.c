// Attitude controller: sequencer, outer-loop signs, rate loops, gain scheduling, fault handling, output bounds.
// Inputs are fed open loop; unless a test says otherwise: dir_w = {1, 0}, qbar = qbar_ref, healthy data.
// Maneuver pinned in setup(): tilt after 0.25 s, 10 deg at 40 deg/s, 160 deg/s^2 is a 0.5 s triangle profile.
#include "test_assert.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "control/att_ctrl.h"
#include "control/mixer_x.h"
#include "utils/control_rate.h"
#include "utils/mathx.h"
#include "utils/quat.h"
#include "sim/sim_rng.h"
#include "test_quat_helpers.h"

#define DT            CONTROL_DT_S
#define TILT_RAD      (10.0f * DEG2RAD)
#define TILT_TICK     ((int)SEC_TO_TICKS(0.25f))
#define PROFILE_TICKS ((int)SEC_TO_TICKS(0.5f))

static att_ctrl_config_t cfg;
static att_ctrl_t c;
static float fins[CANARD_COUNT];

static void setup(void)
{
    cfg                      = att_ctrl_config_default();
    cfg.vertical_time_s      = 0.25f;
    cfg.tilt_angle_rad       = TILT_RAD;
    cfg.tilt_max_rate_rads   = 40.0f * DEG2RAD;
    cfg.tilt_max_accel_rads2 = 160.0f * DEG2RAD;
    att_ctrl_init(&c, &cfg);
}

static att_ctrl_input_t nominal_input(void)
{
    return (att_ctrl_input_t){
        .q          = quat_identity(),
        .q_valid    = true,
        .rate_fresh = true,
        .qbar_pa    = cfg.qbar_ref_pa,
        .mode       = ATT_CTRL_MODE_ARMED,
        .dir_w      = {1.0f, 0.0f},
    };
}

static void step(const att_ctrl_input_t *in) { att_ctrl_step(&c, in, fins); }

static void run(const att_ctrl_input_t *in, int ticks)
{
    for (int i = 0; i < ticks; i++) step(in);
}

static float max_abs_fin(void) { return test_max_abs(fins, CANARD_COUNT); }

static bool all_finite(const float *v, int n)
{
    for (int i = 0; i < n; i++)
        if (!isfinite(v[i])) return false;
    return true;
}

static void test_phase_names(void)
{
    CHECK(strcmp(att_ctrl_phase_name(ATT_CTRL_IDLE), "IDLE") == 0);
    CHECK(strcmp(att_ctrl_phase_name(ATT_CTRL_VERTICAL), "VERTICAL") == 0);
    CHECK(strcmp(att_ctrl_phase_name(ATT_CTRL_TILT), "TILT") == 0);
    CHECK(strcmp(att_ctrl_phase_name(ATT_CTRL_HOLD), "HOLD") == 0);
    CHECK(strcmp(att_ctrl_phase_name(ATT_CTRL_RETURN), "RETURN") == 0);
    CHECK(strcmp(att_ctrl_phase_name(ATT_CTRL_ABORT), "ABORT") == 0);
    CHECK(strcmp(att_ctrl_phase_name(ATT_CTRL_ROLL_HOLD), "ROLL_HOLD") == 0);
    CHECK(strcmp(att_ctrl_phase_name((att_ctrl_phase_t)99), "UNKNOWN") == 0);
}

static void test_disarm_zeroes_and_rearm_reseeds(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    in.mode             = ATT_CTRL_MODE_OFF;
    in.rate_b[0]        = 0.5f;
    for (int i = 0; i < 10; i++) {
        fins[0] = fins[1] = fins[2] = fins[3] = 1.0f;
        step(&in);
        for (int k = 0; k < CANARD_COUNT; k++) CHECK(fins[k] == 0.0f);
        CHECK(c.phase == ATT_CTRL_IDLE);
    }

    in.mode      = ATT_CTRL_MODE_ARMED;
    in.rate_b[2] = -0.3f;
    run(&in, (int)SEC_TO_TICKS(0.5f));
    CHECK(c.phase == ATT_CTRL_TILT);
    CHECK(max_abs_fin() > 0.0f);

    in.mode = ATT_CTRL_MODE_OFF;
    step(&in);
    for (int k = 0; k < CANARD_COUNT; k++) CHECK(fins[k] == 0.0f);
    CHECK(c.phase == ATT_CTRL_IDLE);
    CHECK(c.armed_ticks == 0);
    for (int a = 0; a < 3; a++) CHECK(c.integ[a] == 0.0f);
    CHECK(c.cfg.kp_att == cfg.kp_att && c.cfg.dt_s == cfg.dt_s);

    /* re-armed tilted 5 deg toward world +y: a fresh setpoint from the measured axis */
    in.mode = ATT_CTRL_MODE_ARMED;
    in.q    = axis_angle(-1.0f, 0.0f, 0.0f, 5.0f * DEG2RAD);
    step(&in);
    CHECK(c.phase == ATT_CTRL_VERTICAL);
    CHECK(c.armed_ticks == 0);
    CHECK_NEAR(c.sp.from[0], 0.0f, 1e-6f);
    CHECK_NEAR(c.sp.from[1], 5.0f * DEG2RAD, 1e-6f);
}

static void test_phase_sequence(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    step(&in);
    CHECK(c.phase == ATT_CTRL_VERTICAL);
    for (int t = 1; t < TILT_TICK; t++) {
        step(&in);
        CHECK(c.phase == ATT_CTRL_VERTICAL);
    }
    step(&in);
    CHECK(c.phase == ATT_CTRL_TILT);

    int t = TILT_TICK;
    while (c.phase == ATT_CTRL_TILT && t < TILT_TICK + 4 * PROFILE_TICKS) {
        step(&in);
        t++;
    }
    CHECK(c.phase == ATT_CTRL_HOLD);
    CHECK(t <= TILT_TICK + PROFILE_TICKS + 2);
    CHECK_NEAR(c.sp.s[0], TILT_RAD, 1e-5f);
    CHECK_NEAR(c.sp.s[1], 0.0f, 1e-5f);

    run(&in, 100);
    CHECK(c.phase == ATT_CTRL_HOLD);

    in.burnout = true;
    step(&in);
    CHECK(c.phase == ATT_CTRL_RETURN);
    run(&in, (int)SEC_TO_TICKS(1.0f));
    CHECK(c.phase == ATT_CTRL_RETURN);
    CHECK_NEAR(c.sp.s[0], 0.0f, 1e-5f);
    CHECK_NEAR(c.sp.s[1], 0.0f, 1e-5f);

    in.burnout = false;
    run(&in, 10);
    CHECK(c.phase == ATT_CTRL_RETURN);
}

static void test_tilt_starts_on_the_tick(void)
{
    setup();
    cfg.vertical_time_s = 0.75f;
    att_ctrl_init(&c, &cfg);
    att_ctrl_input_t in = nominal_input();
    run(&in, (int)SEC_TO_TICKS(0.75f));
    CHECK(c.phase == ATT_CTRL_VERTICAL);
    step(&in);
    CHECK(c.phase == ATT_CTRL_TILT);
}

static void test_bumpless(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    in.q                = axis_angle(-1.0f, 0.0f, 0.0f, 8.0f * DEG2RAD); /* nose 8 deg toward world +y */
    step(&in);
    CHECK(c.phase == ATT_CTRL_VERTICAL);
    const float mag = hypotf(c.sp.s[0], c.sp.s[1]);
    CHECK_NEAR(mag, 8.0f * DEG2RAD, 1e-4f);
    CHECK_NEAR(c.sp.s[0] / mag, 0.0f, 1e-4f);
    CHECK_NEAR(c.sp.s[1] / mag, 1.0f, 1e-4f);
    CHECK_LT(hypotf(c.rate_sp[0], c.rate_sp[1]), 1e-3f);
}

static void test_burnout_mid_tilt(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    run(&in, TILT_TICK + 1 + PROFILE_TICKS / 2);
    CHECK(c.phase == ATT_CTRL_TILT);
    const float s0[2] = {c.sp.s[0], c.sp.s[1]};
    CHECK(hypotf(s0[0], s0[1]) > 3.0f * DEG2RAD);

    in.burnout = true;
    step(&in);
    CHECK(c.phase == ATT_CTRL_RETURN);
    CHECK(hypotf(c.sp.s[0] - s0[0], c.sp.s[1] - s0[1]) <= cfg.tilt_max_rate_rads * DT + 1e-7f);

    run(&in, (int)SEC_TO_TICKS(1.0f));
    CHECK_NEAR(c.sp.s[0], 0.0f, 1e-5f);
    CHECK_NEAR(c.sp.s[1], 0.0f, 1e-5f);
}

/* Arms vertical, then feeds q with the setpoint still vertical. */
static void outer_loop_at(quat_t q)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    step(&in);
    in.q = q;
    step(&in);
    CHECK(c.sp.s[0] == 0.0f && c.sp.s[1] == 0.0f);
}

static void test_outer_loop_sign(void)
{
    const float err = 5.0f * DEG2RAD;

    outer_loop_at(axis_angle(1.0f, 0.0f, 0.0f, err)); /* nose toward world -y */
    CHECK(c.rate_sp[0] < 0.0f);
    CHECK_NEAR(c.rate_sp[0], -cfg.kp_att * err, 1e-4f);
    CHECK_LT(fabsf(c.rate_sp[1]), 1e-6f);
    CHECK(c.rate_sp[2] == 0.0f);

    outer_loop_at(axis_angle(0.0f, 1.0f, 0.0f, err)); /* nose toward world +x */
    CHECK(c.rate_sp[1] < 0.0f);
    CHECK_NEAR(c.rate_sp[1], -cfg.kp_att * err, 1e-4f);
    CHECK_LT(fabsf(c.rate_sp[0]), 1e-6f);
    CHECK(c.rate_sp[2] == 0.0f);

    /* rolled 90 deg first: body +Y lies along world -x, so the world -x correction is about body +Y */
    outer_loop_at(quat_mul(axis_angle(1.0f, 0.0f, 0.0f, err), axis_angle(0.0f, 0.0f, 1.0f, PI_F / 2.0f)));
    CHECK_NEAR(c.rate_sp[1], cfg.kp_att * err, 1e-4f);
    CHECK_LT(fabsf(c.rate_sp[0]), 1e-5f);
    CHECK(c.rate_sp[2] == 0.0f);

    /* rate setpoint norm clamped */
    outer_loop_at(axis_angle(0.0f, 1.0f, 0.0f, 60.0f * DEG2RAD));
    CHECK_NEAR(hypotf(c.rate_sp[0], c.rate_sp[1]), cfg.rate_limit_rads, 1e-5f);
}

/* A positive body rate on any axis commands a negative moment about it, through the mixer. */
static void test_rate_damping_every_axis(void)
{
    for (int axis = 0; axis < 3; axis++) {
        setup();
        att_ctrl_input_t in = nominal_input();
        in.rate_b[axis]     = 0.2f;
        run(&in, 20);
        float u[3], want[CANARD_COUNT];
        for (int a = 0; a < 3; a++) {
            CHECK(a == axis ? c.integ[a] < 0.0f : c.integ[a] == 0.0f);
            u[a] = cfg.kp_rate[a] * c.gain_scale * -in.rate_b[a] + c.integ[a];
        }
        mixer_x(u, cfg.canard_roll_pos_rad, cfg.max_deflection_rad, want);
        CHECK_ARRAY_NEAR(fins, want, CANARD_COUNT, 1e-6f);
    }
}

static void test_integrator_freezes_on_saturation(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    /* roll error whose first-tick P path alone is twice the canard limit */
    const float err = 2.0f * cfg.max_deflection_rad / cfg.kp_rate[2];
    in.rate_b[2]    = -err;
    step(&in);
    CHECK(c.mix_scale < 1.0f);
    const float frozen = c.integ[2];
    CHECK(frozen > 0.0f && frozen < cfg.rate_int_limit_rad);
    for (int t = 0; t < 100; t++) {
        step(&in);
        CHECK(c.integ[2] == frozen);
    }

    /* an error that unwinds the command, without reversing it, still integrates while saturated */
    CHECK(c.mix_scale < 1.0f);
    in.rate_b[2] = 0.5f * frozen / cfg.kp_rate[2];
    step(&in);
    CHECK(c.integ[2] < frozen);
}

/* A steady roll-rate error that never saturates the mixer stops integrating at the limit. */
static void test_integrator_clamps_at_its_limit(void)
{
    setup();
    cfg.vertical_time_s = 1000.0f; /* stay VERTICAL: no pitch or yaw error */
    att_ctrl_init(&c, &cfg);
    att_ctrl_input_t in = nominal_input();
    in.rate_b[2]        = -2.0f;
    run(&in, (int)SEC_TO_TICKS(20.0f));
    CHECK(c.mix_scale == 1.0f);
    CHECK(c.integ[2] == cfg.rate_int_limit_rad);
}

/* First tick with a pitch-rate error at qbar_pa; returns the gain scale. */
static float first_step(float qbar_pa, float out[CANARD_COUNT])
{
    setup();
    att_ctrl_input_t in = nominal_input();
    in.qbar_pa          = qbar_pa;
    in.rate_b[0]        = 0.1f;
    step(&in);
    memcpy(out, fins, sizeof fins);
    return c.gain_scale;
}

static void test_gain_schedule(void)
{
    float out_ref[CANARD_COUNT], out_half[CANARD_COUNT];
    CHECK(first_step(cfg.qbar_ref_pa, out_ref) == 1.0f);
    CHECK_NEAR(first_step(cfg.qbar_ref_pa / 2.0f, out_half), 2.0f, 1e-6f);
    CHECK(out_ref[0] != 0.0f);
    for (int i = 0; i < CANARD_COUNT; i++) CHECK_NEAR(out_half[i], 2.0f * out_ref[i], 1e-6f);

    const float unknown[] = {0.0f, -10.0f, NAN, INFINITY};
    for (unsigned k = 0; k < sizeof unknown / sizeof unknown[0]; k++) {
        float out[CANARD_COUNT];
        first_step(unknown[k], out);
        CHECK(c.gain_scale == 1.0f);
        CHECK(!c.below_qbar_floor);
        CHECK(all_finite(out, CANARD_COUNT));
    }

    float out[CANARD_COUNT];
    first_step(1.0f, out);
    CHECK(c.gain_scale == cfg.gain_scale_max);
    first_step(1e7f, out);
    CHECK(c.gain_scale == cfg.gain_scale_min);
}

static void test_below_floor_holds_integrator(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    in.rate_b[0]        = 0.2f;
    in.rate_b[1]        = -0.1f;
    in.rate_b[2]        = 0.3f;
    run(&in, (int)SEC_TO_TICKS(1.0f));
    float held[3];
    for (int a = 0; a < 3; a++) {
        CHECK(fabsf(c.integ[a]) > 1e-3f);
        held[a] = c.integ[a];
    }

    float want[CANARD_COUNT];
    mixer_x(held, cfg.canard_roll_pos_rad, cfg.max_deflection_rad, want);

    in.qbar_pa = 0.5f * cfg.qbar_floor_pa;
    run(&in, 30);
    CHECK(c.below_qbar_floor);
    CHECK_ARRAY_NEAR(fins, want, CANARD_COUNT, 1e-6f);

    in.rate_b[0] = -1.0f;
    in.rate_b[1] = 0.7f;
    in.rate_b[2] = -0.4f;
    for (int t = 0; t < 20; t++) {
        step(&in);
        CHECK_ARRAY_NEAR(fins, want, CANARD_COUNT, 1e-6f);
    }
    for (int a = 0; a < 3; a++) CHECK(c.integ[a] == held[a]);
}

static void test_data_fault_abort_and_resume(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    run(&in, (int)SEC_TO_TICKS(1.0f));
    CHECK(c.phase == ATT_CTRL_HOLD);
    const float slew_step = cfg.deflection_slew_rads * DT;
    CHECK(max_abs_fin() > 2.0f * slew_step);

    in.q_valid = false;
    for (int t = 1; t < cfg.abort_debounce_ticks; t++) {
        step(&in);
        CHECK(c.phase == ATT_CTRL_HOLD);
    }
    float prev[CANARD_COUNT], integ_at_abort[3];
    memcpy(prev, fins, sizeof fins);
    step(&in);
    CHECK(c.aborted);
    CHECK(c.phase == ATT_CTRL_HOLD);
    memcpy(integ_at_abort, c.integ, sizeof integ_at_abort);

    for (int t = 0; t < 50; t++) {
        for (int i = 0; i < CANARD_COUNT; i++) {
            CHECK_NEAR(fabsf(fins[i]), fmaxf(fabsf(prev[i]) - slew_step, 0.0f), 1e-6f);
            CHECK(fins[i] * prev[i] >= 0.0f);
        }
        memcpy(prev, fins, sizeof fins);
        step(&in);
        CHECK(c.aborted);
        for (int a = 0; a < 3; a++) CHECK(c.integ[a] == integ_at_abort[a]);
    }
    for (int i = 0; i < CANARD_COUNT; i++) CHECK(fins[i] == 0.0f);

    /* healthy again, airframe drifted 5 deg toward world +y */
    in.q_valid = true;
    in.q       = axis_angle(-1.0f, 0.0f, 0.0f, 5.0f * DEG2RAD);
    for (int t = 1; t < cfg.recover_debounce_ticks; t++) {
        step(&in);
        CHECK(c.aborted);
    }
    step(&in);
    CHECK(!c.aborted);
    CHECK(c.phase == ATT_CTRL_HOLD);
    CHECK_NEAR(c.sp.from[0], 0.0f, 1e-6f);
    CHECK_NEAR(c.sp.from[1], 5.0f * DEG2RAD, 1e-6f);
    CHECK(hypotf(c.sp.s[0] - c.sp.from[0], c.sp.s[1] - c.sp.from[1]) <= cfg.tilt_max_rate_rads * DT);

    run(&in, (int)SEC_TO_TICKS(1.0f));
    CHECK(c.phase == ATT_CTRL_HOLD);
    CHECK_NEAR(c.sp.s[0], TILT_RAD, 1e-5f);
    CHECK_NEAR(c.sp.s[1], 0.0f, 1e-5f);
}

/* Ticks of the fault produced by spoil() until ABORT, from HOLD; -1 if none within 100. */
static int ticks_to_abort(void (*spoil)(att_ctrl_input_t *))
{
    setup();
    att_ctrl_input_t in = nominal_input();
    run(&in, (int)SEC_TO_TICKS(1.0f));
    spoil(&in);
    for (int t = 1; t <= 100; t++) {
        step(&in);
        CHECK(all_finite(fins, CANARD_COUNT));
        if (c.aborted) return t;
    }
    return -1;
}

static void spoil_stale(att_ctrl_input_t *in) { in->rate_fresh = false; }
static void spoil_rate_nan(att_ctrl_input_t *in) { in->rate_b[1] = NAN; }
static void spoil_rate_inf(att_ctrl_input_t *in) { in->rate_b[2] = -INFINITY; }
static void spoil_q_nan(att_ctrl_input_t *in) { in->q.y = NAN; }

static void test_gyro_and_quaternion_faults(void)
{
    CHECK(ticks_to_abort(spoil_stale) == cfg.abort_debounce_ticks);
    CHECK(ticks_to_abort(spoil_rate_nan) == cfg.abort_debounce_ticks);
    CHECK(ticks_to_abort(spoil_rate_inf) == cfg.abort_debounce_ticks);
    CHECK(ticks_to_abort(spoil_q_nan) == cfg.abort_debounce_ticks);

    /* a single stale gyro sample holds the canards and the integrators */
    setup();
    att_ctrl_input_t in = nominal_input();
    run(&in, (int)SEC_TO_TICKS(1.0f));
    float before[CANARD_COUNT], integ[3];
    memcpy(before, fins, sizeof fins);
    memcpy(integ, c.integ, sizeof integ);
    in.rate_fresh = false;
    step(&in);
    CHECK(c.phase == ATT_CTRL_HOLD);
    for (int i = 0; i < CANARD_COUNT; i++) CHECK(fins[i] == before[i]);
    for (int a = 0; a < 3; a++) CHECK(c.integ[a] == integ[a]);

    /* a second fault run inside an abort keeps it aborted, in the same phase */
    in.rate_fresh = true;
    in.q_valid    = false;
    run(&in, cfg.abort_debounce_ticks);
    CHECK(c.aborted && c.phase == ATT_CTRL_HOLD);
    in.q_valid = true;
    run(&in, 10);
    in.q_valid = false;
    run(&in, 2 * cfg.abort_debounce_ticks);
    CHECK(c.aborted && c.phase == ATT_CTRL_HOLD);
    in.q_valid = true;
    run(&in, cfg.recover_debounce_ticks);
    CHECK(!c.aborted && c.phase == ATT_CTRL_HOLD);

    /* burnout during an abort moves the phase to RETURN at once; recovery continues there */
    in.q_valid = false;
    run(&in, cfg.abort_debounce_ticks);
    CHECK(c.aborted);
    in.burnout = true;
    step(&in);
    CHECK(c.aborted && c.phase == ATT_CTRL_RETURN);
    in.q_valid = true;
    run(&in, cfg.recover_debounce_ticks);
    CHECK(!c.aborted && c.phase == ATT_CTRL_RETURN);
}

static void check_state_finite(void)
{
    CHECK(all_finite(fins, CANARD_COUNT));
    CHECK(all_finite(c.rate_sp, 3) && all_finite(c.integ, 3));
    CHECK(all_finite(c.sp.s, 2) && all_finite(c.sp.from, 2) && all_finite(c.tilt_meas, 2));
    CHECK(isfinite(c.gain_scale) && isfinite(c.mix_scale));
}

static void test_nan_never_propagates(void)
{
    setup();
    bool aborted = false, resumed = false;
    const int seg = (int)SEC_TO_TICKS(0.5f);
    for (int t = 0; t < 8 * seg; t++) {
        att_ctrl_input_t in = nominal_input();
        in.q                = axis_angle(0.6f, 0.8f, 0.0f, 3.0f * DEG2RAD);
        in.rate_b[0]        = 0.1f;
        in.rate_b[2]        = -0.2f;
        switch (t / seg) {
            case 0: /* single-tick blips, below the debounce */
            case 4:
                if (t % 13 == 0) in.rate_b[t % 3] = NAN;
                if (t % 17 == 0) in.q.x = NAN;
                if (t % 19 == 0) in.qbar_pa = NAN;
                if (t % 23 == 0) in.dir_w[0] = NAN;
                break;
            case 1: in.rate_b[1] = NAN; break;
            case 3:
                in.q.w     = NAN;
                in.qbar_pa = INFINITY;
                break;
            case 5:
                in.q.z       = INFINITY;
                in.rate_b[0] = NAN;
                in.dir_w[1]  = INFINITY;
                break;
            case 6:
                in.burnout   = true;
                in.rate_b[2] = NAN;
                break;
            default: break;
        }
        step(&in);
        check_state_finite();
        if (c.aborted)
            aborted = true;
        else if (aborted)
            resumed = true;
    }
    CHECK(aborted && resumed);
    CHECK(c.phase == ATT_CTRL_RETURN);
}

static void test_no_rate_abort(void)
{
    const float rates[][3] = {{0.0f, 0.0f, 20.0f}, {20.0f, -20.0f, 0.0f}};
    for (unsigned k = 0; k < sizeof rates / sizeof rates[0]; k++) {
        setup();
        att_ctrl_input_t in = nominal_input();
        memcpy(in.rate_b, rates[k], sizeof in.rate_b);
        for (int t = 0; t < (int)SEC_TO_TICKS(1.0f); t++) {
            step(&in);
            CHECK(!c.aborted);
        }
    }
}

static void test_bad_dir_w_stays_vertical(void)
{
    const float bad[][2] = {{NAN, 0.0f}, {0.0f, INFINITY}, {0.0f, 0.0f}};
    for (unsigned k = 0; k < sizeof bad / sizeof bad[0]; k++) {
        setup();
        att_ctrl_input_t in = nominal_input();
        in.dir_w[0]         = bad[k][0];
        in.dir_w[1]         = bad[k][1];
        for (int t = 0; t < (int)SEC_TO_TICKS(1.0f); t++) {
            step(&in);
            CHECK(!c.aborted);
            CHECK(c.sp.s[0] == 0.0f && c.sp.s[1] == 0.0f);
            check_state_finite();
        }
        CHECK(c.phase == ATT_CTRL_HOLD);
    }

    /* a non-unit direction still tilts by tilt_angle_rad */
    setup();
    att_ctrl_input_t in = nominal_input();
    in.dir_w[0]         = 0.0f;
    in.dir_w[1]         = 3.0f;
    run(&in, (int)SEC_TO_TICKS(1.0f));
    CHECK(c.phase == ATT_CTRL_HOLD);
    CHECK_NEAR(c.sp.s[0], 0.0f, 1e-5f);
    CHECK_NEAR(c.sp.s[1], cfg.tilt_angle_rad, 1e-5f);
}

static uint32_t rng_state;

static float urand(float lo, float hi) { return (float)sim_rng_uniform(&rng_state, lo, hi); }

static void test_output_bounds(void)
{
    setup();
    rng_state                = sim_rng_seed(12345u);
    float prev[CANARD_COUNT] = {0};
    const float slew_step    = cfg.deflection_slew_rads * DT;
    for (int t = 0; t < 10000; t++) {
        att_ctrl_input_t in = nominal_input();
        in.q = quat_normalize((quat_t){urand(-1, 1), urand(-1, 1), urand(-1, 1), urand(-1, 1)});
        for (int a = 0; a < 3; a++) in.rate_b[a] = urand(-10.0f, 10.0f);
        in.qbar_pa = urand(-1000.0f, 60000.0f);
        if (t % 7 == 0) in.qbar_pa = urand(0.0f, 2.0f * cfg.qbar_floor_pa);
        const float az = urand(-PI_F, PI_F);
        in.dir_w[0]    = cosf(az);
        in.dir_w[1]    = sinf(az);
        in.burnout     = t > 6000;
        step(&in);
        for (int i = 0; i < CANARD_COUNT; i++) {
            CHECK(fabsf(fins[i]) <= cfg.max_deflection_rad + 1e-6f);
            CHECK(fabsf(fins[i] - prev[i]) <= slew_step + 1e-6f);
            prev[i] = fins[i];
        }
        CHECK(!c.aborted);
    }
}

/* Roll hold with a body rate on every axis, run for 50 ticks. */
static att_ctrl_input_t roll_hold_spun_up(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    in.mode             = ATT_CTRL_MODE_ROLL_HOLD;
    in.rate_b[0]        = 0.3f;
    in.rate_b[1]        = -0.2f;
    in.rate_b[2]        = 0.5f;
    run(&in, 50);
    return in;
}

/* Before arming only the roll loop runs: equal canards opposing the roll rate, pitch and yaw untouched. */
static void test_roll_hold_drives_roll_only(void)
{
    roll_hold_spun_up();
    CHECK(c.phase == ATT_CTRL_ROLL_HOLD);
    CHECK(c.integ[0] == 0.0f && c.integ[1] == 0.0f);
    CHECK(c.integ[2] < 0.0f);
    CHECK(fins[0] < 0.0f);
    for (int i = 1; i < CANARD_COUNT; i++) CHECK_NEAR(fins[i], fins[0], 1e-6f);
}

static void test_roll_integrator_carries_into_arming(void)
{
    att_ctrl_input_t in = roll_hold_spun_up();
    const float held    = c.integ[2];
    in.mode             = ATT_CTRL_MODE_ARMED;
    in.rate_b[2]        = 0.0f;
    step(&in);
    CHECK(c.phase == ATT_CTRL_VERTICAL);
    CHECK(c.armed_ticks == 0);
    CHECK_NEAR(c.integ[2], held, 1e-6f);
}

static void test_leaving_roll_hold_unarmed_clears_state(void)
{
    att_ctrl_input_t in = roll_hold_spun_up();
    in.mode             = ATT_CTRL_MODE_OFF;
    step(&in);
    CHECK(c.phase == ATT_CTRL_IDLE);
    CHECK(c.integ[2] == 0.0f);
    CHECK(max_abs_fin() == 0.0f);
}

/* A gyro outage in roll hold holds the command through the debounce, aborts, and resumes as when armed. */
static void test_roll_hold_gyro_fault_aborts_and_resumes(void)
{
    att_ctrl_input_t in = roll_hold_spun_up();
    const float before  = fins[0];
    in.rate_fresh       = false;
    run(&in, cfg.abort_debounce_ticks - 1);
    CHECK(fins[0] == before);
    run(&in, (int)SEC_TO_TICKS(0.5f));
    CHECK(c.aborted && c.phase == ATT_CTRL_ROLL_HOLD);
    CHECK(max_abs_fin() == 0.0f);

    in.rate_fresh = true;
    run(&in, cfg.recover_debounce_ticks - 1);
    CHECK(c.aborted);
    step(&in);
    CHECK(!c.aborted && c.phase == ATT_CTRL_ROLL_HOLD);
}

/* Arming during a roll-hold abort enters the maneuver; recovery continues there, not in roll hold. */
static void test_arming_in_roll_hold_abort_resumes_vertical(void)
{
    att_ctrl_input_t in = roll_hold_spun_up();
    in.rate_fresh       = false;
    run(&in, (int)SEC_TO_TICKS(0.1f));
    CHECK(c.aborted);
    in.mode       = ATT_CTRL_MODE_ARMED;
    in.rate_fresh = true;
    step(&in);
    CHECK(c.aborted && c.phase == ATT_CTRL_VERTICAL);
    run(&in, cfg.recover_debounce_ticks - 1);
    CHECK(!c.aborted && c.phase == ATT_CTRL_VERTICAL);
}

/* The maneuver clock runs through an abort: a fault across the tilt tick resumes in the tilt, from the
 * measured axis, while the canards stay neutral until recovery. */
static void test_phases_advance_through_an_abort(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    run(&in, TILT_TICK / 2);
    CHECK(c.phase == ATT_CTRL_VERTICAL);
    in.q_valid = false;
    run(&in, TILT_TICK);
    CHECK(c.aborted && c.phase != ATT_CTRL_VERTICAL);
    CHECK(max_abs_fin() == 0.0f);

    in.q_valid = true;
    run(&in, cfg.recover_debounce_ticks);
    CHECK(!c.aborted);
    CHECK(c.phase == ATT_CTRL_TILT || c.phase == ATT_CTRL_HOLD);
    run(&in, PROFILE_TICKS);
    CHECK(c.phase == ATT_CTRL_HOLD);
    CHECK_NEAR(c.sp.s[0], TILT_RAD, 1e-5f);
}

/* While aborted the logged phase is ABORT; the controller keeps its real phase. */
static void test_reported_phase_shows_the_abort(void)
{
    setup();
    att_ctrl_input_t in = nominal_input();
    run(&in, (int)SEC_TO_TICKS(1.0f));
    CHECK(att_ctrl_reported_phase(&c) == ATT_CTRL_HOLD);
    in.q_valid = false;
    run(&in, cfg.abort_debounce_ticks);
    CHECK(att_ctrl_reported_phase(&c) == ATT_CTRL_ABORT);
    CHECK(c.phase == ATT_CTRL_HOLD);
}

/* Below the qbar floor roll hold keeps its roll trim and stops integrating. */
static void test_roll_hold_below_floor_keeps_trim(void)
{
    att_ctrl_input_t in = roll_hold_spun_up();
    const float held    = c.integ[2];
    in.qbar_pa          = 0.5f * cfg.qbar_floor_pa;
    run(&in, (int)SEC_TO_TICKS(0.5f));
    CHECK(c.integ[2] == held);
    CHECK(fins[0] < 0.0f);
    for (int i = 1; i < CANARD_COUNT; i++) CHECK_NEAR(fins[i], fins[0], 1e-6f);
}

int main(void)
{
    test_phase_names();
    test_disarm_zeroes_and_rearm_reseeds();
    test_phase_sequence();
    test_tilt_starts_on_the_tick();
    test_bumpless();
    test_burnout_mid_tilt();
    test_outer_loop_sign();
    test_rate_damping_every_axis();
    test_integrator_freezes_on_saturation();
    test_integrator_clamps_at_its_limit();
    test_gain_schedule();
    test_below_floor_holds_integrator();
    test_data_fault_abort_and_resume();
    test_gyro_and_quaternion_faults();
    test_nan_never_propagates();
    test_no_rate_abort();
    test_bad_dir_w_stays_vertical();
    test_output_bounds();
    test_roll_hold_drives_roll_only();
    test_roll_integrator_carries_into_arming();
    test_leaving_roll_hold_unarmed_clears_state();
    test_roll_hold_gyro_fault_aborts_and_resumes();
    test_arming_in_roll_hold_abort_resumes_vertical();
    test_phases_advance_through_an_abort();
    test_reported_phase_shows_the_abort();
    test_roll_hold_below_floor_keeps_trim();
    return test_report("test_att_ctrl");
}
