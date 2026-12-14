// Sensor models: gyro bias, IMU delay line, barometer failure; gust statistics and length scales.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../test_assert.h"

#include "gust.h"
#include "sensors.h"
#include "sim_math.h"
#include "utils/control_rate.h"

#define FT_M 0.3048

static sensors_config_t quiet_config(void)
{
    sensors_config_t c = sensors_config_default();
    c.gyro_noise_rads  = 0.0;
    c.accel_noise_mps2 = 0.0;
    return c;
}

static void test_gyro_bias_adds_to_every_sample(void)
{
    sensors_config_t c  = quiet_config();
    c.gyro_bias_rads[0] = 0.001;
    c.gyro_bias_rads[2] = -0.002;
    sensors_t s;
    sensors_init(&s, &c);
    plant_t p = {.q = {1.0, 0.0, 0.0, 0.0}, .w_b = {0.1, 0.2, 0.3}};
    flight_core_input_t in;
    sensors_sample(&s, &p, 0.0, 0, &in);
    CHECK_NEAR(in.gyro_rads[0], 0.101, 1e-7);
    CHECK_NEAR(in.gyro_rads[1], 0.2, 1e-7);
    CHECK_NEAR(in.gyro_rads[2], 0.298, 1e-7);
}

static void test_imu_delay_reads_recorded_substeps_back(void)
{
    sensors_config_t c   = quiet_config();
    c.imu_delay_substeps = 3;
    sensors_t s;
    sensors_init(&s, &c);
    plant_t p = {.q = {1.0, 0.0, 0.0, 0.0}};
    flight_core_input_t in;

    p.w_b[1] = 9.0;
    sensors_sample(&s, &p, 0.0, 0, &in);
    CHECK_NEAR(in.gyro_rads[1], 9.0, 1e-6); /* nothing recorded yet: current state */

    for (int k = 1; k <= 10; k++) {
        p.w_b[1]                   = (double)k;
        p.diag.specific_force_b[2] = 10.0 * k;
        sensors_record_imu(&s, &p);
    }
    sensors_sample(&s, &p, 0.0, 1, &in);
    CHECK_NEAR(in.gyro_rads[1], 7.0, 1e-6);
    CHECK_NEAR(in.accel_mps2[2], 70.0, 1e-5);
}

static void test_baro_silent_from_the_failure_tick(void)
{
    sensors_config_t c = sensors_config_default();
    c.baro_fail_tick   = 200;
    sensors_t s;
    sensors_init(&s, &c);
    plant_t p = {.q = {1.0, 0.0, 0.0, 0.0}};
    flight_core_input_t in;
    uint32_t last_new = 0;
    for (uint32_t k = 0; k < 400; k++) {
        sensors_sample(&s, &p, 100.0, k, &in);
        if (in.baro_new) last_new = k;
    }
    CHECK(last_new > 150 && last_new < 200);
    CHECK(in.baro_age_us >= (399u - last_new) * CONTROL_TICK_MS * 1000u);
}

static void test_gust_length_scales_follow_mil_f_8785c(void)
{
    double l_uv, l_w;
    gust_length_scales(100.0 * FT_M, &l_uv, &l_w);
    CHECK_NEAR(l_w, 100.0 * FT_M, 1e-9);
    CHECK_NEAR(l_uv, 100.0 / pow(0.177 + 0.0823, 1.2) * FT_M, 1e-9);
    gust_length_scales(3000.0 * FT_M, &l_uv, &l_w);
    CHECK_NEAR(l_uv, 1750.0 * FT_M, 1e-9);
    CHECK_NEAR(l_w, 1750.0 * FT_M, 1e-9);
    gust_length_scales(0.0, &l_uv, &l_w);
    CHECK_NEAR(l_w, 10.0 * FT_M, 1e-9);
}

static void test_gust_variance_and_correlation(void)
{
    const double sigma = 2.0, dt = 0.002, height = 500.0 * FT_M, v = 100.0;
    double l_uv, l_w;
    gust_length_scales(height, &l_uv, &l_w);
    gust_t g;
    gust_init(&g, sigma, 90.0, 7);
    const int n    = 400000;
    double sum2[3] = {0.0}, lag[3] = {0.0};
    const int lag_steps = (int)lround(l_w / v / dt); /* one vertical correlation length */
    double hist[4096][3];
    for (int k = 0; k < n; k++) {
        gust_step(&g, dt, height, v);
        for (int i = 0; i < 3; i++) {
            sum2[i] += g.comp[i] * g.comp[i];
            if (k >= lag_steps) lag[i] += g.comp[i] * hist[(k - lag_steps) % 4096][i];
            hist[k % 4096][i] = g.comp[i];
        }
    }
    for (int i = 0; i < 3; i++) CHECK_NEAR(sqrt(sum2[i] / n), sigma, 0.1 * sigma);
    CHECK_NEAR(lag[2] / sum2[2], exp(-1.0), 0.1);

    double w[3];
    gust_velocity_w(&g, w);
    CHECK_NEAR(w[1], -g.comp[0], 1e-12); /* wind from +y blows toward -y */
    CHECK_NEAR(w[0], g.comp[1], 1e-12);
    CHECK(w[2] == g.comp[2]);
}

int main(void)
{
    test_gyro_bias_adds_to_every_sample();
    test_imu_delay_reads_recorded_substeps_back();
    test_baro_silent_from_the_failure_tick();
    test_gust_length_scales_follow_mil_f_8785c();
    test_gust_variance_and_correlation();
    return test_report("test_sensors");
}
