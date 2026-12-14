/* mixer_x composed with the 6DOF plant: a command about each body axis gives a moment about that axis only. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../test_assert.h"

#include "aero_file.h"
#include "config/airframe.h"
#include "control/mixer_x.h"
#include "plant.h"
#include "sim_math.h"
#include "synthetic_model.h"
#include "utils/mathx.h"

#define H_S 0.0005

static aero_model_t model;
static plant_config_t cfg;
static plant_t p;

static void setup(void) { synthetic_model(&model, &cfg); }

/* moment_b after one plant step from straight, non-rotating flight at 100 m/s after burnout, canards at mixer_x(u). */
static void moment_for(const float u[3], double m[3])
{
    static const float pos_deg[CANARD_COUNT] = AIRFRAME_CANARD_ROLL_POS_DEG;
    float pos_rad[CANARD_COUNT], d[CANARD_COUNT];
    double delta[CANARD_COUNT];
    char err[256];

    for (int i = 0; i < CANARD_COUNT; i++) pos_rad[i] = pos_deg[i] * DEG2RAD;
    CHECK(mixer_x(u, pos_rad, AIRFRAME_MAX_DEFLECTION_DEG * DEG2RAD, d) == 1.0f);
    for (int i = 0; i < CANARD_COUNT; i++) delta[i] = d[i];

    plant_init(&p, &cfg);
    p.on_rail          = false;
    p.t_s              = 3.0;
    p.pos_w[2]         = 500.0;
    p.vel_w[2]         = 100.0;
    const bool stepped = plant_step(&p, &cfg, delta, H_S, err, sizeof err);
    if (!stepped) fprintf(stderr, "plant_step failed: %s\n", err);
    CHECK(stepped);
    memcpy(m, p.diag.moment_b, sizeof p.diag.moment_b);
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
