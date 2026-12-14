#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "utils/quat.h"
#include "utils/mathx.h"

/* Attitude and navigation estimator: Mahony attitude, accel/baro vertical channel. */

/* Accel magnitude window inside which the accelerometer is trusted as gravity. */
#define ACCEL_TRUST_MIN (0.7f * G0_MS2)
#define ACCEL_TRUST_MAX (1.3f * G0_MS2)

/* Mahony filter state. */
typedef struct
{
    float integral[3];
    float ref_mag_h[2];
    bool mag_ref_inited;
} mahony_t;

typedef struct
{
    float baro_tau_s;      /* complementary blend time constant on pos Z */
    float baro_vel_tau_s;  /* pull of vel Z toward the baro velocity */
    float acc_bias_tau_s;  /* pad accel-bias learning time constant */
    float imu_max_stale_s; /* q_valid drops after this long without IMU data */
    int n_avg;             /* accel ring length (capped by ATTITUDE_N_AVG) */
    int n_calib;           /* pad gravity samples before seeding quat */
    float gyro_bias_tau_s; /* pad gyro-bias averaging time constant */
    /* Pad stillness, required before the gyro bias learns: */
    float still_rate_max_rads; /* |gyro| per axis below this */
    float still_tilt_rad;      /* low-passed gravity direction within this of its anchor */
    float still_dir_tau_s;     /* time constant of that low-pass */
    float still_learn_delay_s; /* the published bias lags learning by at least this; a break undoes it */
    float still_mag_tol;       /* |accel| within this fraction of g */
    float still_time_s;        /* ...continuously for this long */
} attitude_config_t;

attitude_config_t attitude_config_default(void);

typedef struct
{
    float accel_mps2[3];
    float gyro_rads[3];
    float mag_ut[3];
    float baro_alt_m; /* above the pad datum; finite */
    float baro_vel_z; /* smoothed baro vertical velocity (soft-aid) */
    bool baro_valid;  /* false = no baro sample, or one too old to fuse */
    bool baro_vel_valid;
    bool imu_valid; /* false = accel/gyro are a held stale sample */
    bool mag_valid;
    /* Accelerometer not measuring gravity (boost, coast): no accel/mag correction or gravity
     * seeding. Phrased as an inhibit so a zeroed input struct keeps standby behaviour. */
    bool corrections_inhibited;
    bool collecting_calib; /* STANDBY and calib not finished */
    bool zupt_active;      /* STANDBY - clamp XY vel/pos, estimate accel bias */
} attitude_input_t;

#define ATTITUDE_N_AVG 20

typedef struct
{
    double sum[3];
    int count;
    bool done;
    float mean[3];
    float mag_mean;
} attitude_grav_calib_t;

typedef struct
{
    attitude_config_t cfg;

    /* outputs */
    quat_t q;
    bool q_valid;
    float acc_original[3]; /* ring-buffer-averaged body accel */
    float acc[3];          /* world frame, gravity removed */
    float vel[3];
    float pos[3];
    float ang_vel[3]; /* body rates; held from the last good sample when not rate_fresh */
    bool rate_fresh;  /* ang_vel was measured this tick, not held */

    attitude_grav_calib_t calib;

    /* internals */
    bool baro_inited;
    float baro_alpha;
    float baro_vel_alpha; /* per tick, from baro_vel_tau_s */
    float acc_bias_gain;  /* per tick, from acc_bias_tau_s */
    float buf[3][ATTITUDE_N_AVG];
    int buf_idx, buf_count;
    int imu_stale_ticks;
    float last_good_acc_original[3];

    mahony_t mahony;
    float acc_bias_w[3];
    /* Learned on the pad while still, frozen after: in flight the vertical is gyro-only. */
    float gyro_bias[3];
    uint32_t gyro_bias_n; /* samples averaged into gyro_bias, saturating */
    float still_dir[3];   /* low-passed unit gravity direction */
    bool still_dir_valid;
    float still_anchor[3]; /* still_dir, normalised, where the still run began */
    bool still_anchor_valid;
    uint32_t still_ticks; /* consecutive still ticks, saturating */
    uint32_t still_need_ticks;
    float still_tilt_sin_sq; /* sin^2(cfg.still_tilt_rad) */
    /* Bias learning ahead of gyro_bias, and its checkpoint that gyro_bias takes every learn_delay_ticks. */
    struct
    {
        float bias[3];
        uint32_t n;
    } bias_learning, bias_newer;
    uint32_t bias_newer_age, learn_delay_ticks;
} attitude_t;

void attitude_init(attitude_t *est, const attitude_config_t *cfg);
void attitude_update(attitude_t *est, const attitude_input_t *in);

/* True once the IMU has been stale longer than imu_max_stale_s: q, vel and pos are frozen. */
bool attitude_imu_lost(const attitude_t *est);

/* ZYX Euler angles [rad] of the current attitude, for logging; out[2] is roll about body Z. */
void attitude_euler(const attitude_t *est, float out[3]);
