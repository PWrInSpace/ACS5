// mixer_x composed with the 6DOF plant: a command about each body axis gives a moment about that axis only.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../test_assert.h"

#include "aero_file.h"
#include "config/airframe.h"
#include "control/mixer_x.h"
#include "plant.h"
#include "sim_math.h"
#include "utils/mathx.h"

#define H_S 0.0005

static aero_model_t model;
static plant_config_t cfg;
static plant_t p;

/* Constant coefficients up to Mach 0.8, 2 s burn, canards ahead of the CG; X-layout canards from airframe.h. */
static void setup(void)
{
    memset(&model, 0, sizeof model);
    snprintf(model.name, sizeof model.name, "synthetic");
    model.ref_diameter_m = 0.1;
    model.ref_area_m2 = SIM_PI * 0.1 * 0.1 / 4.0;
    model.length_m = 1.7;
    model.rail_length_m = 3.0;
    model.site_altitude_m = 100.0;
    model.canard_max_deflection_deg = 30.0;
    model.canard_stall_deg = 15.0;
    model.canard_x_cp_m = 0.5;
    model.canard_mac_radius_m = 0.07;
    model.n_aero = 2;
    model.aero[0] = (aero_row_t){
        .mach = 0.0, .nose_cna = 2.0, .nose_x_cp_m = 0.2, .tail_cna = 17.0, .tail_x_cp_m = 1.6,
        .canard_fin_cna = 1.2, .tail_clp = -50.0, .canard_clp = -2.6, .canard_roll_forcing = 0.84,
        .cd_off = 0.5, .cd_on = 0.46,
    };
    model.aero[1] = model.aero[0];
    model.aero[1].mach = 0.8;
    model.n_mass = 2;
    model.mass[0] = (mass_row_t){.t_s = 0.0, .thrust_n = 200.0, .mass_kg = 5.0, .x_cg_m = 1.1,
                                 .ixx_kgm2 = 0.012, .iyy_kgm2 = 1.3};
    model.mass[1] = (mass_row_t){.t_s = 2.0, .thrust_n = 200.0, .mass_kg = 4.5, .x_cg_m = 1.05,
                                 .ixx_kgm2 = 0.011, .iyy_kgm2 = 1.2};

    cfg = (plant_config_t){.aero = &model, .canard_roll_pos_deg = AIRFRAME_CANARD_ROLL_POS_DEG};
}

/* moment_b after one plant step from straight, non-rotating flight at 100 m/s after burnout, canards at mixer_x(u). */
static void moment_for(const float u[3], double m[3])
{
    static const float pos_deg[4] = AIRFRAME_CANARD_ROLL_POS_DEG;
    float pos_rad[4], d[4];
    double delta[4];
    char err[256];

    for (int i = 0; i < 4; i++) pos_rad[i] = pos_deg[i] * DEG2RAD;
    CHECK(mixer_x(u, pos_rad, AIRFRAME_MAX_DEFLECTION_RAD, d) == 1.0f);
    for (int i = 0; i < 4; i++) delta[i] = d[i];

    plant_init(&p, &cfg);
    p.on_rail = false;
    p.t_s = 3.0;
    p.pos_w[2] = 500.0;
    p.vel_w[2] = 100.0;
    if (!plant_step(&p, &cfg, delta, H_S, err, sizeof err))
        fprintf(stderr, "plant_step failed: %s\n", err);
    memcpy(m, p.moment_b, sizeof p.moment_b);
}

static void test_axis(int axis)
{
    float u[3] = {0.0f, 0.0f, 0.0f};
    double m[3];
    u[axis] = 0.05f;
    moment_for(u, m);
    CHECK(m[axis] > 0.0);
    for (int j = 0; j < 3; j++)
        if (j != axis) CHECK_LT(fabs(m[j]), 1e-6 * m[axis]);
}

int main(void)
{
    setup();
    CHECK(model.canard_x_cp_m < model.mass[1].x_cg_m);
    for (int axis = 0; axis < 3; axis++) test_axis(axis);
    return test_report("test_mixer_plant");
}
