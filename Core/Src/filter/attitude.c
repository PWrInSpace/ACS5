#include "filter/attitude.h"

#include "utils/control_rate.h"
#include "utils/mathx.h"

#include <math.h>

#define Ki_acc           0.00002f
#define Kp_accel         0.5f
#define Kp_mag           0.25f
#define Ki               0.005f
#define BARO_VEL_ALPHA   0.02f
#define ACCEL_CLAMP_MPS2 (200.0f * 9.81f)

attitude_config_t attitude_config_default(void)
{
    return (attitude_config_t){
        .dt_s                = CONTROL_DT_S,
        .baro_tau_s          = 0.5f,
        .imu_max_stale_s     = 0.1f,
        .n_avg               = ATTITUDE_N_AVG,
        .n_calib             = (int)SEC_TO_TICKS(20.0f),
        .gyro_bias_tau_s     = 5.0f,
        .still_rate_max_rads = 5.0f * DEG2RAD,
        .still_tilt_rad      = 0.1f * DEG2RAD,
        .still_dir_tau_s     = 0.5f,
        .still_learn_delay_s = 0.6f,
        .still_mag_tol       = 0.05f,
        .still_time_s        = 3.0f,
    };
}

void attitude_init(attitude_t *est, const attitude_config_t *cfg)
{
    *est     = (attitude_t){0};
    est->cfg = *cfg;
    if (est->cfg.n_avg < 1) est->cfg.n_avg = 1;
    if (est->cfg.n_avg > ATTITUDE_N_AVG) est->cfg.n_avg = ATTITUDE_N_AVG;
    if (est->cfg.n_calib < 1) est->cfg.n_calib = 1;
    est->baro_alpha          = cfg->baro_tau_s / (cfg->baro_tau_s + cfg->dt_s);
    est->q                   = quat_identity();
    est->calib.mag_mean      = GRAVITY;
    est->still_need_ticks    = (uint32_t)(est->cfg.still_time_s / est->cfg.dt_s + 0.5f);
    est->learn_delay_ticks   = (uint32_t)(est->cfg.still_learn_delay_s / est->cfg.dt_s + 0.5f);
    const float sin_tilt     = sinf(est->cfg.still_tilt_rad);
    est->still_tilt_sin_sq   = sin_tilt * sin_tilt;
    est->mahony.ref_mag_h[0] = 1.0f;
}

static quat_t quat_from_gravity(const float body_grav[3])
{
    float mag = vec3_norm(body_grav);
    if (mag < ACCEL_TRUST_MIN || mag > ACCEL_TRUST_MAX) return quat_identity();

    float bx = body_grav[0] / mag, by = body_grav[1] / mag, bz = body_grav[2] / mag;
    float ax = by, ay = -bx;
    float axis_mag = sqrtf(ax * ax + ay * ay);
    float angle    = acosf(clampf(bz, -1.0f, 1.0f));

    if (axis_mag < 1e-6f) return (bz > 0.0f) ? quat_identity() : (quat_t){0, 1, 0, 0};

    ax /= axis_mag;
    ay /= axis_mag;
    float s = sinf(angle * 0.5f), c = cosf(angle * 0.5f);
    return quat_normalize((quat_t){c, ax * s, ay * s, 0.0f});
}

static void calib_push(attitude_t *est, const float a[3])
{
    if (est->calib.done) return;
    est->calib.sum[0] += (double)a[0];
    est->calib.sum[1] += (double)a[1];
    est->calib.sum[2] += (double)a[2];
    if (++est->calib.count >= est->cfg.n_calib) {
        float inv = 1.0f / (float)est->cfg.n_calib;
        for (int i = 0; i < 3; i++) est->calib.mean[i] = (float)est->calib.sum[i] * inv;
        est->calib.mag_mean = vec3_norm(est->calib.mean);
        if (est->calib.mag_mean < 0.1f) est->calib.mag_mean = GRAVITY;
        est->calib.done = true;
    }
}

void attitude_reset(attitude_t *est)
{
    est->vel[0] = est->vel[1] = est->vel[2] = 0.0f;
    est->pos[0]                             = 0.0f;
    est->pos[1]                             = 0.0f;
    if (est->last_good_baro_alt_valid) est->pos[2] = est->last_good_baro_alt;

    est->buf_idx         = 0;
    est->buf_count       = 0;
    est->imu_stale_ticks = 0;
    for (int i = 0; i < 3; i++) est->last_good_acc_original[i] = 0.0f;

    est->ang_vel[0] = est->ang_vel[1] = est->ang_vel[2] = 0.0f;
    /* Learned state survives: the accel bias converges over about 100 s, longer than the reset period. */
}

/* True after still_time_s of continuous stillness. Gravity direction catches slow tilts;
 * the rate gate catches rotation about the vertical, which gravity cannot see. */
static bool pad_is_still(attitude_t *est, const float gyro[3], const float acc[3])
{
    const attitude_config_t *c = &est->cfg;
    /* Right after attitude_reset the ring holds a few samples, too noisy to judge. */
    if (est->buf_count < c->n_avg) return est->still_ticks >= est->still_need_ticks;

    const float g_ref = est->calib.done ? est->calib.mag_mean : GRAVITY;
    const float mag   = vec3_norm(acc);

    bool quiet = mag > 0.0f && fabsf(mag - g_ref) <= c->still_mag_tol * g_ref;
    for (int i = 0; i < 3; i++) quiet = quiet && fabsf(gyro[i]) <= c->still_rate_max_rads;

    /* Low-passed: a per-sample tilt test over 3 s fails on one noise spike among 1500 samples. */
    if (mag > 0.0f) {
        const float a = est->still_dir_valid ? c->dt_s / fmaxf(c->still_dir_tau_s, c->dt_s) : 1.0f;
        for (int i = 0; i < 3; i++) est->still_dir[i] += a * (acc[i] / mag - est->still_dir[i]);
        est->still_dir_valid = true;
    }
    const float dir_norm = vec3_norm(est->still_dir);
    float u[3]           = {0};
    if (dir_norm > 0.0f)
        for (int i = 0; i < 3; i++) u[i] = est->still_dir[i] / dir_norm;

    if (quiet && est->still_anchor_valid) {
        float cross[3];
        vec3_cross(u, est->still_anchor, cross);
        quiet = vec3_dot(cross, cross) <= est->still_tilt_sin_sq;
    }

    if (!quiet || !est->still_anchor_valid) {
        for (int i = 0; i < 3; i++) est->still_anchor[i] = u[i];
        est->still_anchor_valid = dir_norm > 0.0f;
        est->still_ticks        = 0;
        return false;
    }
    if (est->still_ticks < UINT32_MAX) est->still_ticks++;
    return est->still_ticks >= est->still_need_ticks;
}

/* While still, learns the gyro sample (a running mean while few samples exist, then an EMA with
   gyro_bias_tau_s) and publishes it to gyro_bias learn_delay_ticks to twice that later; a break discards
   what is not yet published. */
static void gyro_bias_update(attitude_t *est, const attitude_input_t *in, const float acc[3])
{
    /* The gate sees slow motion only after its low-pass delay; samples before it must never be published. */
    if (!in->zupt_active || !pad_is_still(est, in->gyro_rads, acc)) {
        for (int i = 0; i < 3; i++) est->bias_learning.bias[i] = est->gyro_bias[i];
        est->bias_learning.n = est->gyro_bias_n;
        est->bias_newer      = est->bias_learning;
        est->bias_newer_age  = 0;
        return;
    }

    if (est->bias_learning.n < UINT32_MAX) est->bias_learning.n++;
    const float alpha = fmaxf(1.0f / (float)est->bias_learning.n,
                              est->cfg.dt_s / fmaxf(est->cfg.gyro_bias_tau_s, est->cfg.dt_s));
    for (int i = 0; i < 3; i++)
        est->bias_learning.bias[i] += alpha * (in->gyro_rads[i] - est->bias_learning.bias[i]);

    if (++est->bias_newer_age >= est->learn_delay_ticks) {
        for (int i = 0; i < 3; i++) est->gyro_bias[i] = est->bias_newer.bias[i];
        est->gyro_bias_n    = est->bias_newer.n;
        est->bias_newer     = est->bias_learning;
        est->bias_newer_age = 0;
    }
}

bool attitude_imu_lost(const attitude_t *est)
{
    return (float)est->imu_stale_ticks * est->cfg.dt_s > est->cfg.imu_max_stale_s;
}

/* Heading error of the body-frame field mag_ut against the pad reference, added to e (body frame) with
 * the mag gain; latches the reference on the first usable sample after calibration. */
static void mag_heading_error(attitude_t *est, const float mag_ut[3], float e[3])
{
    mahony_t *m = &est->mahony;
    if (!vec3_finite(mag_ut) || !(vec3_norm(mag_ut) > 1.0f)) return;

    float m_w[3] = {0};
    quat_rotate(est->q, mag_ut, m_w);
    float hx = m_w[0], hy = m_w[1];
    float h_mag = sqrtf(hx * hx + hy * hy);
    if (!(h_mag > 0.5f)) return;
    hx /= h_mag;
    hy /= h_mag;

    if (!m->mag_ref_inited && est->calib.done) {
        m->ref_mag_h[0]   = hx;
        m->ref_mag_h[1]   = hy;
        m->mag_ref_inited = true;
    }
    if (!m->mag_ref_inited) return;

    /* measured x expected, as in the accel term; reversed, it is positive feedback on heading. */
    float yaw_err_world = hx * m->ref_mag_h[1] - hy * m->ref_mag_h[0];
    float err_w[3]      = {0.0f, 0.0f, yaw_err_world};
    float err_b[3]      = {0};
    quat_rotate(quat_conj(est->q), err_w, err_b);
    for (int i = 0; i < 3; i++) e[i] += Kp_mag / Kp_accel * err_b[i];
}

/* Mahony attitude update: accel (+ optional mag) feedback correction, then body rates
 * integrated into q. avg[] and in->mag_ut are body frame; g* is the bias-free gyro. */
static void mahony_step(attitude_t *est, const attitude_input_t *in, const float avg[3], float gx, float gy,
                        float gz)
{
    if (!est->q_valid) return;

    mahony_t *m     = &est->mahony;
    quat_t *q       = &est->q;
    const float dt  = est->cfg.dt_s;
    float e[3]      = {0.0f, 0.0f, 0.0f};
    float accel_mag = vec3_norm(avg);
    /* A decelerating airframe can read about 1 g of drag, so the flight phase gates the
     * corrections; the magnitude window only catches a faulty sensor. */
    bool accel_trustworthy =
        !in->corrections_inhibited && (accel_mag >= ACCEL_TRUST_MIN && accel_mag <= ACCEL_TRUST_MAX);

    if (accel_trustworthy) {
        float v[3]    = {2.0f * (q->x * q->z - q->w * q->y), 2.0f * (q->w * q->x + q->y * q->z),
                         q->w * q->w - q->x * q->x - q->y * q->y + q->z * q->z};
        float inv_mag = 1.0f / accel_mag;
        float a_n[3]  = {avg[0] * inv_mag, avg[1] * inv_mag, avg[2] * inv_mag};
        vec3_cross(a_n, v, e);

        if (in->mag_valid) mag_heading_error(est, in->mag_ut, e);
    }

    for (int i = 0; i < 3; i++) m->integral[i] = clampf(m->integral[i] + Ki * e[i] * dt, -0.1f, 0.1f);

    float gxc = gx + Kp_accel * e[0] + m->integral[0];
    float gyc = gy + Kp_accel * e[1] + m->integral[1];
    float gzc = gz + Kp_accel * e[2] + m->integral[2];

    quat_t q_dot    = quat_mul(*q, (quat_t){0.0f, gxc, gyc, gzc});
    quat_t q_cand   = {q->w + 0.5f * q_dot.w * dt, q->x + 0.5f * q_dot.x * dt, q->y + 0.5f * q_dot.y * dt,
                       q->z + 0.5f * q_dot.z * dt};
    float q_norm_sq = q_cand.w * q_cand.w + q_cand.x * q_cand.x + q_cand.y * q_cand.y + q_cand.z * q_cand.z;
    if (q_norm_sq > 1e-6f && isfinite(q_norm_sq)) *q = quat_normalize(q_cand);
}

void attitude_update(attitude_t *est, const attitude_input_t *in)
{
    const float dt  = est->cfg.dt_s;
    const int n_avg = est->cfg.n_avg;

    if (!isfinite(dt) || dt <= 0.0001f) return;

    if (!in->imu_valid) {
        est->rate_fresh = false;
        est->imu_stale_ticks++;
        if (attitude_imu_lost(est)) est->q_valid = false;
        return;
    }
    est->imu_stale_ticks = 0;

    const float alpha = est->baro_alpha;

    float raw_ax = isfinite(in->accel_mps2[0]) ? in->accel_mps2[0] : est->last_good_acc_original[0];
    float raw_ay = isfinite(in->accel_mps2[1]) ? in->accel_mps2[1] : est->last_good_acc_original[1];
    float raw_az = isfinite(in->accel_mps2[2]) ? in->accel_mps2[2] : est->last_good_acc_original[2];

    float baro_alt = in->baro_alt_m;
    if (isfinite(baro_alt)) {
        est->last_good_baro_alt       = baro_alt;
        est->last_good_baro_alt_valid = true;
    } else {
        baro_alt = est->last_good_baro_alt_valid ? est->last_good_baro_alt : est->pos[2];
    }

    const float raw_a[3] = {raw_ax, raw_ay, raw_az};
    for (int i = 0; i < 3; i++) {
        est->buf[i][est->buf_idx]      = raw_a[i];
        est->last_good_acc_original[i] = raw_a[i];
    }
    if (++est->buf_idx >= n_avg) est->buf_idx = 0;
    if (est->buf_count < n_avg) est->buf_count++;

    float avg[3]    = {0};
    float inv_count = 1.0f / (float)est->buf_count;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < est->buf_count; j++) avg[i] += est->buf[i][j];
        avg[i] *= inv_count;
    }
    est->acc_original[0] = avg[0];
    est->acc_original[1] = avg[1];
    est->acc_original[2] = avg[2];

    float gx, gy, gz;
    est->rate_fresh = vec3_finite(in->gyro_rads);
    if (est->rate_fresh) {
        gyro_bias_update(est, in, avg);
        gx = in->gyro_rads[0] - est->gyro_bias[0];
        gy = in->gyro_rads[1] - est->gyro_bias[1];
        gz = in->gyro_rads[2] - est->gyro_bias[2];
    } else {
        gx = est->ang_vel[0];
        gy = est->ang_vel[1];
        gz = est->ang_vel[2];
    }

    if (in->collecting_calib) calib_push(est, avg);

    if (!est->q_valid) {
        /* In flight, validity returns on the held quaternion, not a gravity reseed:
         * docs/design.md#attitude-recovery-after-an-imu-stall */
        if (in->corrections_inhibited && quat_finite(est->q)) est->q_valid = true;

        if (!in->corrections_inhibited && est->calib.done) {
            quat_t q0 = quat_from_gravity(est->calib.mean);
            if (quat_finite(q0)) {
                est->q       = q0;
                est->q_valid = true;
            }
        }
    }

    mahony_step(est, in, avg, gx, gy, gz);

    float accel_mag        = vec3_norm(avg);
    bool accel_trustworthy = (accel_mag >= ACCEL_TRUST_MIN && accel_mag <= ACCEL_TRUST_MAX);

    float accel_world[3] = {0};
    quat_rotate(est->q, avg, accel_world);

    float grav_to_remove = est->calib.done ? est->calib.mag_mean : GRAVITY;
    accel_world[2] -= grav_to_remove;
    for (int i = 0; i < 3; i++) accel_world[i] -= est->acc_bias_w[i];

    for (int i = 0; i < 3; i++) est->acc[i] = clampf(accel_world[i], -ACCEL_CLAMP_MPS2, ACCEL_CLAMP_MPS2);

    if (in->zupt_active && est->q_valid && accel_trustworthy) {
        for (int i = 0; i < 3; i++) est->acc_bias_w[i] += Ki_acc * est->acc[i];
        for (int i = 0; i < 3; i++) est->acc_bias_w[i] = clampf(est->acc_bias_w[i], -1.0f, 1.0f);
    }

    if (!est->baro_inited && in->baro_valid) {
        est->pos[2]      = baro_alt;
        est->baro_inited = true;
    }

    for (int i = 0; i < 3; i++) est->vel[i] += est->acc[i] * dt;

    if (in->zupt_active) {
        est->vel[0] = 0.0f;
        est->vel[1] = 0.0f;
        est->pos[0] = 0.0f;
        est->pos[1] = 0.0f;
    }

    if (est->baro_inited && in->baro_vel_valid && isfinite(in->baro_vel_z)) {
        est->vel[2] = (1.0f - BARO_VEL_ALPHA) * est->vel[2] + BARO_VEL_ALPHA * in->baro_vel_z;
    }

    est->pos[0] += est->vel[0] * dt;
    est->pos[1] += est->vel[1] * dt;

    float imu_pos_z = est->pos[2] + est->vel[2] * dt;
    est->pos[2] =
        (est->baro_inited && in->baro_valid) ? alpha * imu_pos_z + (1.0f - alpha) * baro_alt : imu_pos_z;

    est->ang_vel[0] = gx;
    est->ang_vel[1] = gy;
    est->ang_vel[2] = gz;
}

void attitude_euler(const attitude_t *est, float out[3])
{
    out[0] = atan2f(2.0f * (est->q.w * est->q.x + est->q.y * est->q.z),
                    1.0f - 2.0f * (est->q.x * est->q.x + est->q.y * est->q.y));
    out[1] = asinf(clampf(2.0f * (est->q.w * est->q.y - est->q.z * est->q.x), -1.0f, 1.0f));
    out[2] = atan2f(2.0f * (est->q.w * est->q.z + est->q.x * est->q.y),
                    1.0f - 2.0f * (est->q.y * est->q.y + est->q.z * est->q.z));
}
