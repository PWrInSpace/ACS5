#include "sensors.h"

#include <math.h>
#include <string.h>

#include "atmos.h"
#include "sim_math.h"
#include "utils/control_rate.h"

/* The flight task polls the barometer and the magnetometer at 100 Hz (Core/Src/tasks/flight_task.c). */
#define POLL_TICKS    HZ_TO_TICKS(100.0f)
/* MS5611_TEMP_EVERY_N of Core/Src/sensor_drivers/baro/ms5611.c */
#define TEMP_EVERY_N  16u
#define KELVIN_OFFSET 273.15

static uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/* Standard normal deviate, Box-Muller. */
static double gauss(uint32_t *state)
{
    /* Never 0, so log(u1) is finite: xorshift32 does not output 0. */
    const double u1 = xorshift32(state) / 4294967296.0;
    const double u2 = xorshift32(state) / 4294967296.0;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * SIM_PI * u2);
}

sensors_config_t sensors_config_default(void)
{
    return (sensors_config_t){
        .gyro_noise_rads = 0.06 * SIM_DEG2RAD,
        .accel_noise_mps2 = 0.02,
        .baro_noise_pa = 1.2,
        .mag_noise_ut = 0.04,
        .mag_field_w_ut = {0.0, 20.0, -45.0},
        .seed = 1,
    };
}

void sensors_init(sensors_t *s, const sensors_config_t *cfg)
{
    memset(s, 0, sizeof *s);
    s->cfg = *cfg;
    if (s->cfg.imu_delay_ticks > SENSORS_IMU_DELAY_MAX)
        s->cfg.imu_delay_ticks = SENSORS_IMU_DELAY_MAX;
    /* MurmurHash3 fmix32: the first xorshift32 outputs of a small seed are small too. */
    uint32_t x = cfg->seed;
    x ^= x >> 16;
    x *= 0x85EBCA6Bu;
    x ^= x >> 13;
    x *= 0xC2B2AE35u;
    x ^= x >> 16;
    /* 0 is the fixed point of xorshift32. */
    s->rng = x != 0u ? x : 0x9E3779B9u;
    s->baro_state = SENSORS_BARO_CONVERT_D1;
}

static void sample_imu(sensors_t *s, const plant_t *p, flight_core_input_t *out)
{
    const unsigned n = SENSORS_IMU_DELAY_MAX + 1u;
    sensors_imu_t now;
    for (int i = 0; i < 3; i++) {
        now.accel_mps2[i] = (float)(p->specific_force_b[i] + s->cfg.accel_noise_mps2 * gauss(&s->rng));
        now.gyro_rads[i] = (float)(p->w_b[i] + s->cfg.gyro_bias_rads[i]
                                   + s->cfg.gyro_noise_rads * gauss(&s->rng));
    }
    if (!s->imu_primed) {
        for (unsigned k = 0; k < n; k++)
            s->imu_ring[k] = now;
        s->imu_primed = true;
    }
    s->imu_head = (s->imu_head + 1u) % n;
    s->imu_ring[s->imu_head] = now;
    const sensors_imu_t *d = &s->imu_ring[(s->imu_head + n - s->cfg.imu_delay_ticks) % n];
    memcpy(out->accel_mps2, d->accel_mps2, sizeof out->accel_mps2);
    memcpy(out->gyro_rads, d->gyro_rads, sizeof out->gyro_rads);
    out->imu_ok = true;
}

static void sample_mag(sensors_t *s, const plant_t *p)
{
    double m_b[3];
    dquat_rotate(dquat_conj(p->q), s->cfg.mag_field_w_ut, m_b);
    for (int i = 0; i < 3; i++)
        s->mag_ut[i] = (float)(m_b[i] + s->cfg.mag_noise_ut * gauss(&s->rng));
}

/* Publishes the last D1 pressure, stamped with its read tick, as ms5611.c compute_and_publish does. */
static void baro_publish(sensors_t *s)
{
    s->baro_pub_dt_s = s->baro_published ? (float)(s->baro_d1_tick - s->baro_pub_tick) * CONTROL_DT_S : 0.0f;
    s->baro_pub_tick = s->baro_d1_tick;
    s->baro_pub_pa = s->baro_d1_pa;
    s->baro_pub_temp_c = s->baro_temp_c;
    s->baro_published = true;
}

/* One ms5611_update step; true when it published a sample. */
static bool poll_baro(sensors_t *s, const plant_t *p, double site_altitude_m, uint32_t tick)
{
    atmos_t air;
    const bool in_isa = atmos_isa(site_altitude_m + p->pos_w[2], &air);
    /* A 9.04 ms OSR 4096 conversion ends before the next 10 ms poll: every wait completes on that poll. */
    switch (s->baro_state) {
    case SENSORS_BARO_CONVERT_D1:
        s->baro_state = SENSORS_BARO_WAIT_D1;
        return false;
    case SENSORS_BARO_WAIT_D1:
        s->baro_d1_pa = in_isa ? (float)(air.p_pa + s->cfg.baro_noise_pa * gauss(&s->rng)) : NAN;
        s->baro_d1_tick = tick;
        if (s->baro_temp_countdown == 0u) {
            s->baro_state = SENSORS_BARO_WAIT_D2;
            return false;
        }
        s->baro_temp_countdown--;
        baro_publish(s);
        return true;
    case SENSORS_BARO_WAIT_D2:
        s->baro_temp_c = in_isa ? (float)(air.t_k - KELVIN_OFFSET) : NAN;
        s->baro_temp_countdown = TEMP_EVERY_N - 1u;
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

    const bool poll = tick % POLL_TICKS == 0u;
    if (poll)
        sample_mag(s, p);
    out->mag_ok = poll;
    memcpy(out->mag_ut, s->mag_ut, sizeof out->mag_ut);

    out->baro_new = poll && poll_baro(s, p, site_altitude_m, tick);
    out->baro_pressure_pa = s->baro_pub_pa;
    out->baro_temp_c = s->baro_pub_temp_c;
    out->baro_dt_s = s->baro_pub_dt_s;
    out->baro_age_us = s->baro_published ? (tick - s->baro_pub_tick) * CONTROL_TICK_MS * 1000u : UINT32_MAX;
}
