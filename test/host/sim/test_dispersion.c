// Dispersion file parser and its application to the model and the plant configuration.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../test_assert.h"

#include "dispersion.h"
#include "sim_math.h"
#include "synthetic_model.h"

#define HEADER "acs5_dispersion 1\n"

static char err[256];

static void check_rejected(const char *what, const char *text, const char *reason)
{
    dispersion_t d;
    err[0] = '\0';
    if (dispersion_parse(text, &d, err, sizeof err)) {
        if (test_fail_()) fprintf(stderr, "%s: accepted\n", what);
    } else if (!strstr(err, reason)) {
        if (test_fail_()) fprintf(stderr, "%s: error '%s' lacks '%s'\n", what, err, reason);
    }
}

static void test_header_only_is_nominal(void)
{
    dispersion_t d;
    CHECK(dispersion_parse(HEADER, &d, err, sizeof err));
    const dispersion_t n = dispersion_nominal();
    CHECK(d.inertia_scale == 1.0 && d.cd_scale == 1.0 && d.canard_eff_scale == 1.0);
    CHECK(d.impulse_scale == 1.0 && d.burn_time_scale == 1.0);
    CHECK(isnan(d.canard_stall_deg) && isnan(n.canard_stall_deg));
    CHECK(d.rail_tilt_deg == 0.0 && d.wind_mps == 0.0 && d.tail_cant_deg == 0.0);
}

static void test_keys_in_any_order(void)
{
    dispersion_t d;
    CHECK(dispersion_parse(HEADER "wind_mps 7.5\n"
                                  "inertia_scale 1.4\n"
                                  "canard_stall_deg 12\n"
                                  "stability_shift_cal -0.5\n"
                                  "roll_interaction -0.25\n"
                                  "thrust_misalign_az_deg 120\n",
                           &d, err, sizeof err));
    CHECK(d.wind_mps == 7.5);
    CHECK(d.inertia_scale == 1.4);
    CHECK(d.canard_stall_deg == 12.0);
    CHECK(d.stability_shift_cal == -0.5);
    CHECK(d.roll_interaction == -0.25);
    CHECK(d.thrust_misalign_az_deg == 120.0);
    CHECK(d.cd_scale == 1.0);
}

static void test_rejections(void)
{
    check_rejected("magic", "acs5_aero 1\n", "not a dispersion file");
    check_rejected("version", "acs5_dispersion 2\n", "unsupported format version");
    check_rejected("unknown key", HEADER "wind_speed 3\n", "unknown key 'wind_speed'");
    check_rejected("twice", HEADER "cd_scale 1.1\ncd_scale 1.2\n", "cd_scale: given twice");
    check_rejected("zero scale", HEADER "inertia_scale 0\n", "outside (0, 10]");
    check_rejected("negative wind", HEADER "wind_mps -1\n", "outside [0, 50]");
    check_rejected("rail at 90", HEADER "rail_tilt_deg 90\n", "outside [0, 89]");
    check_rejected("comma", HEADER "cd_scale 1,1\n", "is not a decimal number");
    check_rejected("nan", HEADER "cd_scale nan\n", "is not a decimal number");
    check_rejected("no value", HEADER "cd_scale\n", "expected '<key> <value>'");
    check_rejected("no final newline", HEADER "cd_scale 1.1", "missing newline");
    check_rejected("empty", "", "missing newline");
    check_rejected("delay above 4 ms", HEADER "imu_delay_ms 4.5\n", "outside [0, 4]");
    check_rejected("zero accel noise scale", HEADER "accel_noise_scale 0\n", "outside (0, 10]");
}

static double impulse(const aero_model_t *m)
{
    double sum = 0.0;
    for (size_t i = 0; i + 1 < m->n_mass; i++)
        sum += 0.5 * (m->mass[i].thrust_n + m->mass[i + 1].thrust_n) * (m->mass[i + 1].t_s - m->mass[i].t_s);
    return sum;
}

static void test_apply_model(void)
{
    aero_model_t nominal, m;
    plant_config_t cfg;
    synthetic_model(&nominal, &cfg);
    m                     = nominal;
    dispersion_t d        = dispersion_nominal();
    d.inertia_scale       = 2.0;
    d.cd_scale            = 0.85;
    d.canard_eff_scale    = 0.5;
    d.canard_stall_deg    = 11.0;
    d.stability_shift_cal = 0.5;
    d.impulse_scale       = 1.05;
    d.burn_time_scale     = 0.95;
    dispersion_apply_model(&d, &m);

    for (size_t i = 0; i < m.n_aero; i++) {
        CHECK_NEAR(m.aero[i].cd_off, 0.85 * nominal.aero[i].cd_off, 1e-15);
        CHECK_NEAR(m.aero[i].cd_on, 0.85 * nominal.aero[i].cd_on, 1e-15);
        CHECK_NEAR(m.aero[i].canard_fin_cna, 0.5 * nominal.aero[i].canard_fin_cna, 1e-15);
        CHECK_NEAR(m.aero[i].canard_roll_forcing, 0.5 * nominal.aero[i].canard_roll_forcing, 1e-15);
        CHECK(m.aero[i].tail_cna == nominal.aero[i].tail_cna);
        CHECK(m.aero[i].canard_clp == nominal.aero[i].canard_clp);
    }
    CHECK(m.canard_stall_deg == 11.0);
    for (size_t i = 0; i < m.n_mass; i++) {
        CHECK_NEAR(m.mass[i].ixx_kgm2, 2.0 * nominal.mass[i].ixx_kgm2, 1e-15);
        CHECK_NEAR(m.mass[i].iyy_kgm2, 2.0 * nominal.mass[i].iyy_kgm2, 1e-15);
        CHECK_NEAR(nominal.mass[i].x_cg_m - m.mass[i].x_cg_m, 0.5 * m.ref_diameter_m, 1e-15);
        CHECK(m.mass[i].mass_kg == nominal.mass[i].mass_kg);
    }
    CHECK_NEAR(m.mass[m.n_mass - 1].t_s, 0.95 * nominal.mass[nominal.n_mass - 1].t_s, 1e-15);
    CHECK_NEAR(impulse(&m), 1.05 * impulse(&nominal), 1e-9 * impulse(&nominal));
}

static void test_nominal_leaves_the_model_unchanged(void)
{
    aero_model_t nominal, m;
    plant_config_t cfg;
    synthetic_model(&nominal, &cfg);
    m                    = nominal;
    const dispersion_t d = dispersion_nominal();
    dispersion_apply_model(&d, &m);
    CHECK(memcmp(&m, &nominal, sizeof m) == 0);
}

static void test_apply_plant(void)
{
    aero_model_t m;
    plant_config_t cfg;
    synthetic_model(&m, &cfg);
    dispersion_t d           = dispersion_nominal();
    d.rail_tilt_deg          = 8.0;
    d.rail_azimuth_deg       = 30.0;
    d.pad_roll_deg           = 45.0;
    d.wind_mps               = 6.0;
    d.wind_from_deg          = 90.0; /* from world +y */
    d.thrust_misalign_deg    = 0.2;
    d.thrust_misalign_az_deg = 270.0;
    d.roll_interaction       = 0.5;
    d.tail_cant_deg          = -0.25;
    dispersion_apply_plant(&d, &cfg);
    CHECK(cfg.rail_tilt_deg == 8.0 && cfg.rail_azimuth_deg == 30.0 && cfg.pad_roll_deg == 45.0);
    CHECK_NEAR(cfg.wind_w[0], 0.0, 1e-12);
    CHECK_NEAR(cfg.wind_w[1], -6.0, 1e-12);
    CHECK(cfg.wind_w[2] == 0.0);
    CHECK(cfg.thrust_misalign_deg == 0.2 && cfg.thrust_misalign_az_deg == 270.0);
    CHECK(cfg.k_int == 0.5 && cfg.tail_cant_deg == -0.25);
    CHECK(cfg.aero == &m);
}

static void test_apply_sensors(void)
{
    dispersion_t d      = dispersion_nominal();
    d.gyro_bias_x_dps   = 0.05;
    d.gyro_bias_z_dps   = -0.1;
    d.accel_noise_scale = 2.5;
    d.imu_delay_ms      = 3.0;
    d.baro_fail_t_s     = 1.001;
    sensors_config_t c  = sensors_config_default();
    const double accel  = c.accel_noise_mps2;
    dispersion_apply_sensors(&d, 15000, 0.0005, &c);
    CHECK_NEAR(c.gyro_bias_rads[0], 0.05 * SIM_DEG2RAD, 1e-15);
    CHECK(c.gyro_bias_rads[1] == 0.0);
    CHECK_NEAR(c.gyro_bias_rads[2], -0.1 * SIM_DEG2RAD, 1e-15);
    CHECK_NEAR(c.accel_noise_mps2, 2.5 * accel, 1e-15);
    CHECK(c.imu_delay_substeps == 6);
    CHECK(c.baro_fail_tick == 15000 + 501);

    c              = sensors_config_default();
    dispersion_t n = dispersion_nominal();
    dispersion_apply_sensors(&n, 15000, 0.0005, &c);
    CHECK(c.baro_fail_tick == UINT32_MAX);
    CHECK(c.imu_delay_substeps == 0);
    CHECK(c.accel_noise_mps2 == accel);
}

static void test_load_missing_file_fails(void)
{
    dispersion_t d;
    err[0] = '\0';
    CHECK(!dispersion_load("/nonexistent/acs5.disp", &d, err, sizeof err));
    CHECK(err[0] != '\0');
}

int main(void)
{
    test_header_only_is_nominal();
    test_keys_in_any_order();
    test_rejections();
    test_apply_model();
    test_nominal_leaves_the_model_unchanged();
    test_apply_plant();
    test_apply_sensors();
    test_load_missing_file_fails();
    return test_report("test_dispersion");
}
