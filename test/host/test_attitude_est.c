// Attitude estimator: gravity seeding, gyro integration, NaN hardening, pad gyro bias.
#include "test_assert.h"
#include <math.h>
#include <stdio.h>

#include "filter/attitude.h"
#include "utils/control_rate.h"
#include "utils/mathx.h"

static attitude_input_t level_input(void)
{
    attitude_input_t in = {0};
    /* Body frame, as the drivers deliver it: +Z runs to the nose, so an upright
     * airframe reads +g there. */
    in.accel_mps2[2]    = GRAVITY;
    in.imu_valid        = true;
    in.collecting_calib = true;
    return in;
}

static void test_gravity_init_level(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    cfg.n_avg             = 4;
    attitude_t est;
    attitude_init(&est, &cfg);
    CHECK(!est.q_valid);

    attitude_input_t in = level_input();
    for (int i = 0; i < 8; i++) attitude_update(&est, &in);

    CHECK(est.q_valid);
    float euler[3];
    attitude_euler(&est, euler);
    CHECK_NEAR(euler[0], 0.0f, 0.05f);
    CHECK_NEAR(euler[1], 0.0f, 0.05f);
    /* An inverted Z reaches the same two Euler angles through a 180 deg flip. */
    CHECK(est.q.w > 0.99f);
}

/* With corrections inhibited (flight), a gravity-magnitude accel is ignored.
 * Why the phase gates corrections, not the magnitude: docs/design.md#accel-corrections-are-gated-by-flight-phase */
static void test_inhibited_corrections_leave_the_estimate_to_the_gyro(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    cfg.n_avg             = 4;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    for (int i = 0; i < 8; i++) attitude_update(&est, &in);
    CHECK(est.q_valid);

    float before[3];
    attitude_euler(&est, before);

    /* 1 g tilted 30 deg off body Z, inside the magnitude window; zero gyro. */
    in.accel_mps2[0]         = GRAVITY * 0.5f;
    in.accel_mps2[2]         = GRAVITY * 0.866f;
    in.corrections_inhibited = true;
    for (int i = 0; i < (int)SEC_TO_TICKS(2.0f); i++) attitude_update(&est, &in);

    float after[3];
    attitude_euler(&est, after);
    CHECK_NEAR(after[0], before[0], 0.01f);
    CHECK_NEAR(after[1], before[1], 0.01f);
}

static void test_gyro_integration_90deg(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    cfg.n_avg             = 4;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    for (int i = 0; i < 8; i++) attitude_update(&est, &in);

    /* Spin about body Z at 90 deg/s for exactly 1 s. */
    in.gyro_rads[2] = PI_F / 2.0f;
    for (int i = 0; i < (int)SEC_TO_TICKS(1.0f); i++) attitude_update(&est, &in);

    float euler[3];
    attitude_euler(&est, euler);
    CHECK_NEAR(euler[2], PI_F / 2.0f, 1e-3f);
    CHECK_NEAR(est.ang_vel[2], PI_F / 2.0f, 1e-4f);
}

static void test_nan_inputs_do_not_poison(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    cfg.n_avg             = 4;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    for (int i = 0; i < 8; i++) attitude_update(&est, &in);

    in.gyro_rads[0]  = NAN;
    in.accel_mps2[1] = NAN;
    for (int i = 0; i < 100; i++) attitude_update(&est, &in);

    CHECK(isfinite(est.q.w) && isfinite(est.pos[2]) && isfinite(est.vel[2]));
}

static void test_reset_clears_kinematics(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    cfg.n_avg             = 4;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    in.baro_alt_m       = 120.0f;
    in.baro_valid       = true;
    for (int i = 0; i < 200; i++) attitude_update(&est, &in);

    est.vel[2] = 5.0f; /* fake accumulated drift */
    CHECK(est.q_valid);
    attitude_reset(&est);
    CHECK(est.vel[2] == 0.0f);
    CHECK_NEAR(est.pos[2], 120.0f, 1.0f); /* reseeded from baro */
    CHECK(est.q_valid);                   /* soft reset preserves attitude */
}

static void test_imu_dropout_drops_q_valid(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    cfg.n_avg             = 4;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    for (int i = 0; i < 10; i++) attitude_update(&est, &in);
    CHECK(est.q_valid);

    /* Short dropout: state held, attitude still trusted. */
    in.imu_valid    = false;
    quat_t q_before = est.q;
    for (int i = 0; i < 10; i++) attitude_update(&est, &in);
    CHECK(est.q_valid);
    CHECK(est.q.w == q_before.w && est.q.x == q_before.x);

    /* Past imu_max_stale_s the attitude is declared lost. */
    int limit_ticks = (int)(cfg.imu_max_stale_s / cfg.dt_s);
    for (int i = 0; i < limit_ticks; i++) attitude_update(&est, &in);
    CHECK(!est.q_valid);
}

/* After an in-flight IMU stall, validity returns on the held quaternion, not a re-seed. */
static void test_imu_stall_in_flight_recovers_validity(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    cfg.n_avg             = 4;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    for (int i = 0; i < 10; i++) attitude_update(&est, &in);
    CHECK(est.q_valid);
    quat_t before = est.q;

    /* Coast: corrections inhibited, then the IMU stops answering. */
    in.corrections_inhibited = true;
    in.imu_valid             = false;
    int limit_ticks          = (int)(cfg.imu_max_stale_s / cfg.dt_s) + 10;
    for (int i = 0; i < limit_ticks; i++) attitude_update(&est, &in);
    CHECK(!est.q_valid);

    in.imu_valid = true;
    attitude_update(&est, &in);

    CHECK(est.q_valid);
    /* Resumed from where it was, not rebuilt out of the drag vector. */
    CHECK_NEAR(est.q.w, before.w, 0.01f);
    CHECK_NEAR(est.q.z, before.z, 0.01f);
}

/* ---- truth model: propagate an attitude and hand back the sensors it implies ---- */

static quat_t truth_step(quat_t q, const float w_body[3], float dt)
{
    quat_t d = quat_mul(q, (quat_t){0.0f, w_body[0], w_body[1], w_body[2]});
    return quat_normalize(
        (quat_t){q.w + 0.5f * d.w * dt, q.x + 0.5f * d.x * dt, q.y + 0.5f * d.y * dt, q.z + 0.5f * d.z * dt});
}

static void body_gravity(quat_t q, float out[3])
{
    float g_w[3] = {0.0f, 0.0f, GRAVITY};
    quat_rotate(quat_conj(q), g_w, out);
}

/* ~50 uT at ~66 deg inclination, which is central Europe. */
static void body_field(quat_t q, float out[3])
{
    float m_w[3] = {14.4f, 14.4f, -45.7f};
    quat_rotate(quat_conj(q), m_w, out);
}

static float attitude_error_deg(quat_t est, quat_t truth)
{
    quat_t e = quat_mul(quat_conj(est), truth);
    return 2.0f * acosf(clampf(fabsf(e.w), -1.0f, 1.0f)) * RAD2DEG;
}

static void seed_level(attitude_t *est, attitude_input_t *in, attitude_config_t *cfg)
{
    *in                  = level_input();
    in->collecting_calib = true;
    for (int i = 0; i < cfg->n_calib + 4; i++) attitude_update(est, in);
    in->collecting_calib = false;
    CHECK(est->q_valid);
    CHECK(est->calib.done);
}

static attitude_config_t bench_config(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    cfg.n_avg             = 4;
    cfg.n_calib           = 8;
    return cfg;
}

/* Angle between estimate and truth after holding a constant body rate; bias_z
 * is added to the reported gyro rate only. */
static float rotation_error_deg(const float w_body[3], float secs, bool mag_on, float bias_z)
{
    attitude_config_t cfg = bench_config();
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in;
    seed_level(&est, &in, &cfg);
    in.mag_valid = mag_on;

    quat_t truth = quat_identity();
    int n        = (int)(secs / cfg.dt_s);
    for (int i = 0; i < n; i++) {
        truth = truth_step(truth, w_body, cfg.dt_s);
        float a[3], m[3];
        body_gravity(truth, a);
        body_field(truth, m);
        for (int k = 0; k < 3; k++) {
            in.accel_mps2[k] = a[k];
            in.gyro_rads[k]  = w_body[k];
            in.mag_ut[k]     = m[k];
        }
        in.gyro_rads[2] += bias_z;
        attitude_update(&est, &in);
    }
    return attitude_error_deg(est.q, truth);
}

static void test_tilt_about_x_tracks_truth(void)
{
    float w[3] = {30.0f / RAD2DEG, 0.0f, 0.0f};
    CHECK_LT(rotation_error_deg(w, 1.0f, false, 0.0f), 2.0f);
}

static void test_tilt_about_y_tracks_truth(void)
{
    float w[3] = {0.0f, 30.0f / RAD2DEG, 0.0f};
    CHECK_LT(rotation_error_deg(w, 1.0f, false, 0.0f), 2.0f);
}

/* Simultaneous rates on all three axes track truth. */
static void test_combined_rotation_tracks_truth(void)
{
    float w[3] = {25.0f / RAD2DEG, -18.0f / RAD2DEG, 40.0f / RAD2DEG};
    CHECK_LT(rotation_error_deg(w, 1.5f, false, 0.0f), 3.0f);
}

/* Real yaw rotation plus a gyro bias: the mag correction closes the error. */
static void test_mag_does_not_fight_real_rotation(void)
{
    float w[3] = {0.0f, 0.0f, 20.0f / RAD2DEG};
    CHECK_LT(rotation_error_deg(w, 6.0f, true, 0.5f / RAD2DEG), 3.0f);
}

static void test_mag_bounds_heading_drift(void)
{
    const float bias = 0.5f / RAD2DEG;
    float drift[2];

    for (int mag_on = 0; mag_on <= 1; mag_on++) {
        attitude_config_t cfg = bench_config();
        attitude_t est;
        attitude_init(&est, &cfg);

        attitude_input_t in;
        seed_level(&est, &in, &cfg);
        in.mag_valid = (mag_on != 0);

        float m[3];
        body_field(quat_identity(), m);
        for (int k = 0; k < 3; k++) in.mag_ut[k] = m[k];
        in.gyro_rads[2] = bias;

        for (int i = 0; i < (int)(30.0f / cfg.dt_s); i++) attitude_update(&est, &in);

        const float axis[3] = {0.0f, 0.0f, 1.0f};
        drift[mag_on]       = fabsf(quat_twist_angle(est.q, axis)) * RAD2DEG;
    }

    CHECK_LT(drift[1], 5.0f);
    CHECK_LT(drift[1], drift[0]);
}

/* Gyro-only (flight) propagation keeps roll twist accurate under coning. */
static void test_coning_does_not_leak_into_roll(void)
{
    attitude_config_t cfg = bench_config();
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in;
    seed_level(&est, &in, &cfg);
    in.corrections_inhibited = true;

    quat_t truth = quat_identity();
    for (int i = 0; i < (int)(4.0f / cfg.dt_s); i++) {
        float t    = (float)i * cfg.dt_s;
        float w[3] = {0.35f * cosf(2.0f * t), 0.35f * sinf(2.0f * t), 1.5f};
        truth      = truth_step(truth, w, cfg.dt_s);
        for (int k = 0; k < 3; k++) in.gyro_rads[k] = w[k];
        attitude_update(&est, &in);
    }

    const float axis[3] = {0.0f, 0.0f, 1.0f};
    float twist_est     = quat_twist_angle(est.q, axis) * RAD2DEG;
    float twist_truth   = quat_twist_angle(truth, axis) * RAD2DEG;
    CHECK_NEAR(twist_est, twist_truth, 2.0f);
}

/* Tilt of the body nose axis from world up, degrees. */
static float nose_tilt_deg(const attitude_t *est)
{
    const float nose[3] = {0.0f, 0.0f, 1.0f};
    float w[3];
    quat_rotate(est->q, nose, w);
    return acosf(clampf(w[2], -1.0f, 1.0f)) * RAD2DEG;
}

/* Meteor-board gyro bias (~0.09 deg/s/axis) learned through 24 s standby resets is gone in gyro-only flight. */
static void test_pad_gyro_bias_is_removed_before_flight(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    attitude_t est;
    attitude_init(&est, &cfg);

    const float bias[3] = {-0.0015f, -0.0014f, 0.0008f}; /* rad/s */
    attitude_input_t in = level_input();
    for (int i = 0; i < 3; i++) in.gyro_rads[i] = bias[i];
    in.zupt_active = true;

    for (int k = 1; k <= (int)SEC_TO_TICKS(60.0f); k++) {
        attitude_update(&est, &in);
        if (k % SEC_TO_TICKS(24.0f) == 0) attitude_reset(&est);
    }
    CHECK(est.q_valid);
    float tilt_launch = nose_tilt_deg(&est);

    in.zupt_active           = false;
    in.corrections_inhibited = true;
    for (int k = 0; k < (int)SEC_TO_TICKS(20.0f); k++) attitude_update(&est, &in);

    float drift = fabsf(nose_tilt_deg(&est) - tilt_launch);
    printf("  pad bias 0.09 deg/s -> 20 s gyro-only tilt drift %.3f deg\n", drift);
    CHECK_LT(drift, 0.1f);
    for (int i = 0; i < 3; i++) CHECK_NEAR(est.ang_vel[i], 0.0f, 1e-4f);
}

/* The standby reset every 24 s keeps the accel bias, which converges over about 100 s. */
static void test_accel_bias_survives_standby_resets(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    attitude_t est;
    attitude_init(&est, &cfg);

    const float bias    = 0.05f; /* m/s^2 along the vertical, appearing after calibration */
    attitude_input_t in = level_input();
    attitude_update(&est, &in);
    CHECK(est.calib.done);
    in.accel_mps2[2] += bias;
    in.zupt_active = true;

    for (int k = 1; k <= (int)SEC_TO_TICKS(60.0f); k++) {
        attitude_update(&est, &in);
        if (k % SEC_TO_TICKS(24.0f) == 0) attitude_reset(&est);
    }
    /* 60 s of a 100 s first-order convergence reach 45 % of the bias. */
    printf("  accel bias after 60 s with resets: %.4f of %.4f m/s2\n", est.acc_bias_w[2], bias);
    CHECK_NEAR(est.acc_bias_w[2], bias * (1.0f - expf(-0.6f)), 0.2f * bias);
}

/* A bump on the rail is motion, not bias: the pad estimate must not absorb it. */
static void test_pad_bump_does_not_corrupt_gyro_bias(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    in.gyro_rads[0]     = -0.0015f;
    in.zupt_active      = true;
    for (int k = 0; k < (int)SEC_TO_TICKS(30.0f); k++) attitude_update(&est, &in);

    in.gyro_rads[0] = 0.52f; /* 30 deg/s for 1 s */
    for (int k = 0; k < (int)SEC_TO_TICKS(1.0f); k++) attitude_update(&est, &in);
    in.gyro_rads[0] = -0.0015f;
    for (int k = 0; k < (int)SEC_TO_TICKS(10.0f); k++) attitude_update(&est, &in);

    CHECK_NEAR(est.gyro_bias[0], (-0.0015f), 1e-4f);
}

/* Powered up while being carried: the first pad samples are motion, the bias must still converge once still. */
static void test_gyro_bias_recovers_from_motion_at_power_up(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    in.zupt_active      = true;
    in.gyro_rads[0]     = 0.2f; /* ~11 deg/s while carried */
    for (int k = 0; k < (int)SEC_TO_TICKS(0.5f); k++) attitude_update(&est, &in);

    in.gyro_rads[0] = -0.0015f;
    for (int k = 0; k < (int)SEC_TO_TICKS(30.0f); k++) attitude_update(&est, &in);

    CHECK_NEAR(est.gyro_bias[0], -0.0015f, 1e-4f);
}

/* Raising the rail at 1.5 deg/s is real rotation below any rate gate; it must not be learned as bias. */
static void test_slow_rail_raise_is_not_learned_as_bias(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    attitude_t est;
    attitude_init(&est, &cfg);

    const float bias_x  = -0.0015f;
    const float rate    = 1.5f * DEG2RAD;
    attitude_input_t in = level_input();
    in.zupt_active      = true;
    in.gyro_rads[0]     = bias_x;
    for (int k = 0; k < (int)SEC_TO_TICKS(10.0f); k++) attitude_update(&est, &in);

    /* Rotate about body X: gravity in the body frame turns the other way. */
    float angle = 0.0f, worst = 0.0f;
    in.gyro_rads[0] = bias_x + rate;
    for (int k = 0; k < (int)SEC_TO_TICKS(20.0f); k++) {
        angle += rate * CONTROL_DT_S;
        in.accel_mps2[1] = GRAVITY * sinf(angle);
        in.accel_mps2[2] = GRAVITY * cosf(angle);
        attitude_update(&est, &in);
        worst = fmaxf(worst, fabsf(est.gyro_bias[0] - bias_x));
    }
    printf("  rail raise: worst bias error %.4f deg/s\n", worst / DEG2RAD);
    CHECK_NEAR(worst, 0.0f, 0.01f * DEG2RAD);
}

/* rate_fresh reports whether ang_vel was measured this tick. */
static void test_rate_fresh_tracks_imu_validity(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    cfg.n_avg             = 4;
    attitude_t est;
    attitude_init(&est, &cfg);
    attitude_input_t in = level_input();
    attitude_update(&est, &in);
    CHECK(est.rate_fresh);

    in.imu_valid = false;
    attitude_update(&est, &in);
    CHECK(!est.rate_fresh);

    in.imu_valid    = true;
    in.gyro_rads[1] = NAN;
    attitude_update(&est, &in);
    CHECK(!est.rate_fresh);
}

/* A standby reset empties the accel ring; the short averages that follow must not break a still run. */
static void test_standby_reset_keeps_still_run(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    in.zupt_active      = true;
    unsigned seed       = 12345u;
    for (int k = 0; k < (int)SEC_TO_TICKS(10.0f); k++) {
        if (k == (int)SEC_TO_TICKS(5.0f)) attitude_reset(&est);
        /* ~1 mg of sample noise: one sample alone tilts ~0.06 deg, the 20-sample mean far less. */
        for (int i = 0; i < 3; i++) {
            seed             = seed * 1103515245u + 12345u;
            float n          = ((float)((seed >> 16) & 0x7FFF) / 32767.0f - 0.5f) * 0.035f;
            in.accel_mps2[i] = (i == 2 ? GRAVITY : 0.0f) + n;
        }
        attitude_update(&est, &in);
    }
    /* Only the two ring fills (power-up and reset) are not counted. */
    CHECK_NEAR((float)est.still_ticks, (float)SEC_TO_TICKS(10.0f) - 2.0f * cfg.n_avg, 2.0f);
}

/* Standard normal deviate from an LCG, Box-Muller. */
static float gauss(unsigned *seed)
{
    *seed          = *seed * 1103515245u + 12345u;
    const float u1 = ((float)((*seed >> 8) & 0xFFFFFF) + 1.0f) / 16777217.0f;
    *seed          = *seed * 1103515245u + 12345u;
    const float u2 = (float)((*seed >> 8) & 0xFFFFFF) / 16777216.0f;
    return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * PI_F * u2);
}

/* Three times the bench accel noise, as a vibrating pad may give: the bias must still be learned. */
static void test_gyro_bias_learns_through_pad_vibration(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    in.zupt_active      = true;
    unsigned seed       = 777u;
    for (int k = 0; k < (int)SEC_TO_TICKS(20.0f); k++) {
        for (int i = 0; i < 3; i++) {
            in.accel_mps2[i] = (i == 2 ? GRAVITY : 0.0f) + 0.024f * gauss(&seed);
            in.gyro_rads[i]  = 0.0026f + 0.001f * gauss(&seed); /* 0.15 deg/s bias, 0.06 deg/s noise */
        }
        attitude_update(&est, &in);
    }
    for (int i = 0; i < 3; i++) CHECK_NEAR(est.gyro_bias[i], 0.0026f, 1e-4f);
}

/* A 0.2 deg step of the pad attitude restarts the still run. */
static void test_tilt_step_restarts_still_run(void)
{
    attitude_config_t cfg = attitude_config_default();
    cfg.n_calib           = 1;
    attitude_t est;
    attitude_init(&est, &cfg);

    attitude_input_t in = level_input();
    in.zupt_active      = true;
    for (int k = 0; k < (int)SEC_TO_TICKS(5.0f); k++) attitude_update(&est, &in);
    CHECK(est.still_ticks >= est.still_need_ticks);

    const float tilt = 0.2f * DEG2RAD;
    in.accel_mps2[1] = GRAVITY * sinf(tilt);
    in.accel_mps2[2] = GRAVITY * cosf(tilt);
    uint32_t least   = UINT32_MAX;
    for (int k = 0; k < (int)SEC_TO_TICKS(2.0f); k++) {
        attitude_update(&est, &in);
        if (est.still_ticks < least) least = est.still_ticks;
    }
    CHECK(least == 0u);
}

int main(void)
{
    test_gravity_init_level();
    test_pad_gyro_bias_is_removed_before_flight();
    test_accel_bias_survives_standby_resets();
    test_pad_bump_does_not_corrupt_gyro_bias();
    test_gyro_bias_recovers_from_motion_at_power_up();
    test_slow_rail_raise_is_not_learned_as_bias();
    test_rate_fresh_tracks_imu_validity();
    test_standby_reset_keeps_still_run();
    test_gyro_bias_learns_through_pad_vibration();
    test_tilt_step_restarts_still_run();
    test_imu_stall_in_flight_recovers_validity();
    test_inhibited_corrections_leave_the_estimate_to_the_gyro();
    test_gyro_integration_90deg();
    test_tilt_about_x_tracks_truth();
    test_tilt_about_y_tracks_truth();
    test_combined_rotation_tracks_truth();
    test_mag_does_not_fight_real_rotation();
    test_mag_bounds_heading_drift();
    test_coning_does_not_leak_into_roll();
    test_nan_inputs_do_not_poison();
    test_reset_clears_kinematics();
    test_imu_dropout_drops_q_valid();
    return test_report("attitude");
}
