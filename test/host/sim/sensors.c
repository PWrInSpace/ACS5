#include "sensors.h"

#include <math.h>
#include <string.h>

#include "atmos.h"
#include "sim_math.h"
#include "sim_rng.h"
#include "sensor_drivers/baro/ms5611_math.h"
#include "utils/control_rate.h"

#define KELVIN_OFFSET 273.15

sensors_config_t sensors_config_default(void)
{
    return (sensors_config_t){
        .gyro_noise_rads  = 0.06 * SIM_DEG2RAD,
        .accel_noise_mps2 = 0.008,
        .baro_noise_pa    = 1.2,
        .mag_noise_ut     = 0.04,
        .mag_field_w_ut   = {0.0, 20.0, -45.0},
        .baro_fail_tick   = UINT32_MAX,
        .seed             = 1,
    };
}

void sensors_init(sensors_t *s, const sensors_config_t *cfg)
{
    memset(s, 0, sizeof *s);
    s->cfg        = *cfg;
    s->rng        = sim_rng_seed(cfg->seed);
    s->baro_state = SENSORS_BARO_CONVERT_D1;
}

void sensors_record_imu(sensors_t *s, const plant_t *p)
{
    sensors_imu_t *e = &s->imu_history[s->imu_head];
    memcpy(e->specific_force_b, p->diag.specific_force_b, sizeof e->specific_force_b);
    memcpy(e->w_b, p->w_b, sizeof e->w_b);
    s->imu_head = (s->imu_head + 1u) % SENSORS_IMU_HISTORY;
    if (s->imu_count < SENSORS_IMU_HISTORY) s->imu_count++;
}

static void sample_imu(sensors_t *s, const plant_t *p, flight_core_input_t *out)
{
    const unsigned delay = s->cfg.imu_delay_substeps;
    const double *sf     = p->diag.specific_force_b;
    const double *w      = p->w_b;
    if (delay > 0u && s->imu_count > delay) {
        const sensors_imu_t *e =
            &s->imu_history[(s->imu_head + SENSORS_IMU_HISTORY - 1u - delay) % SENSORS_IMU_HISTORY];
        sf = e->specific_force_b;
        w  = e->w_b;
    }
    for (int i = 0; i < 3; i++) {
        out->accel_mps2[i] = (float)(sf[i] + s->cfg.accel_noise_mps2 * sim_rng_gauss(&s->rng));
        out->gyro_rads[i] =
            (float)(w[i] + s->cfg.gyro_bias_rads[i] + s->cfg.gyro_noise_rads * sim_rng_gauss(&s->rng));
    }
    out->imu_ok = true;
}

static void sample_mag(sensors_t *s, const plant_t *p)
{
    double m_b[3];
    dquat_rotate(dquat_conj(p->q), s->cfg.mag_field_w_ut, m_b);
    for (int i = 0; i < 3; i++) s->mag_ut[i] = (float)(m_b[i] + s->cfg.mag_noise_ut * sim_rng_gauss(&s->rng));
}

/* Publishes the last D1 pressure, stamped with its read tick, as ms5611.c compute_and_publish does. */
static void baro_publish(sensors_t *s)
{
    s->baro_pub_dt_s = s->baro_published ? (float)(s->baro_d1_tick - s->baro_pub_tick) * CONTROL_DT_S : 0.0f;
    s->baro_pub_tick = s->baro_d1_tick;
    s->baro_pub_pa   = s->baro_d1_pa;
    s->baro_pub_temp_c = s->baro_temp_c;
    s->baro_published  = true;
}

/* One ms5611_update step; true when it published a sample. */
static bool poll_baro(sensors_t *s, const plant_t *p, double site_altitude_m, uint32_t tick)
{
    atmos_t air;
    const bool in_isa = atmos_isa(site_altitude_m + p->pos_w[2], &air);
    /* A 9.04 ms OSR 4096 conversion ends before the next 10 ms poll: every wait completes on that poll. */
    switch (s->baro_state) {
        case SENSORS_BARO_CONVERT_D1: s->baro_state = SENSORS_BARO_WAIT_D1; return false;
        case SENSORS_BARO_WAIT_D1:
            s->baro_d1_pa = in_isa ? (float)(air.p_pa + s->cfg.baro_noise_pa * sim_rng_gauss(&s->rng)) : NAN;
            s->baro_d1_tick = tick;
            if (s->baro_temp_countdown == 0u) {
                s->baro_state = SENSORS_BARO_WAIT_D2;
                return false;
            }
            s->baro_temp_countdown--;
            baro_publish(s);
            return true;
        case SENSORS_BARO_WAIT_D2:
            s->baro_temp_c         = in_isa ? (float)(air.t_k - KELVIN_OFFSET) : NAN;
            s->baro_temp_countdown = MS5611_TEMP_EVERY_N - 1u;
            baro_publish(s);
            s->baro_state = SENSORS_BARO_WAIT_D1;
            return true;
    }
    return false;
}

void sensors_sample(sensors_t *s, const plant_t *p, double site_altitude_m, uint32_t tick,
                    flight_core_input_t *out)
{
    *out = (flight_core_input_t){0};
    sample_imu(s, p, out);

    const bool mag_poll = tick % FLIGHT_CORE_MAG_POLL_TICKS == 0u;
    if (mag_poll) sample_mag(s, p);
    out->mag_new = mag_poll;
    memcpy(out->mag_ut, s->mag_ut, sizeof out->mag_ut);

    out->baro_new = tick % FLIGHT_CORE_BARO_POLL_TICKS == 0u && tick < s->cfg.baro_fail_tick &&
                    poll_baro(s, p, site_altitude_m, tick);
    out->baro_pressure_pa = s->baro_pub_pa;
    out->baro_temp_c      = s->baro_pub_temp_c;
    out->baro_dt_s        = s->baro_pub_dt_s;
    out->baro_age_us = s->baro_published ? (tick - s->baro_pub_tick) * CONTROL_TICK_MS * 1000u : UINT32_MAX;
}
