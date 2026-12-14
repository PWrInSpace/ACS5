/* X-layout canard mixer: per-axis patterns and uniform saturation scaling. */
#include <math.h>

#include "test_assert.h"

#include "config/airframe.h"
#include "control/mixer_x.h"
#include "utils/mathx.h"

#define LIMIT (AIRFRAME_MAX_DEFLECTION_DEG * DEG2RAD)
#define TOL   1e-6f

static const float AIRFRAME_POS_DEG[CANARD_COUNT] = AIRFRAME_CANARD_ROLL_POS_DEG;
static const float ROTATED_POS_DEG[CANARD_COUNT]  = {10.0f, 100.0f, 190.0f, 280.0f};

static void to_rad(const float deg[CANARD_COUNT], float rad[CANARD_COUNT])
{
    for (int i = 0; i < CANARD_COUNT; i++) rad[i] = deg[i] * DEG2RAD;
}

static void test_roll_command_deflects_all_four_equally(void)
{
    const float u[3] = {0.0f, 0.0f, 0.1f};
    float pos[CANARD_COUNT], d[CANARD_COUNT];
    to_rad(AIRFRAME_POS_DEG, pos);
    CHECK(mixer_x(u, pos, LIMIT, d) == 1.0f);
    for (int i = 0; i < CANARD_COUNT; i++) CHECK_NEAR(d[i], 0.1f, TOL);
}

static void check_pitch_yaw_patterns(const float pos_deg[CANARD_COUNT])
{
    const float ux[3] = {0.1f, 0.0f, 0.0f};
    const float uy[3] = {0.0f, 0.1f, 0.0f};
    float pos[CANARD_COUNT], d[CANARD_COUNT];
    to_rad(pos_deg, pos);

    CHECK(mixer_x(ux, pos, LIMIT, d) == 1.0f);
    for (int i = 0; i < CANARD_COUNT; i++) CHECK_NEAR(d[i], -0.1f * cosf(pos[i]), TOL);

    CHECK(mixer_x(uy, pos, LIMIT, d) == 1.0f);
    for (int i = 0; i < CANARD_COUNT; i++) CHECK_NEAR(d[i], -0.1f * sinf(pos[i]), TOL);
}

static void test_pitch_yaw_patterns(void)
{
    check_pitch_yaw_patterns(AIRFRAME_POS_DEG);
    check_pitch_yaw_patterns(ROTATED_POS_DEG);
}

static void test_saturation_scales_uniformly(void)
{
    const float u[3] = {0.5f, 0.0f, 0.2f};
    float pos[CANARD_COUNT], d[CANARD_COUNT], free_d[CANARD_COUNT];
    to_rad(AIRFRAME_POS_DEG, pos);
    for (int i = 0; i < CANARD_COUNT; i++) free_d[i] = u[2] - u[0] * cosf(pos[i]);
    CHECK(test_max_abs(free_d, CANARD_COUNT) > LIMIT);

    const float scale = mixer_x(u, pos, LIMIT, d);
    CHECK_LT(scale, 1.0f);
    CHECK_NEAR(scale, LIMIT / test_max_abs(free_d, CANARD_COUNT), TOL);
    CHECK_NEAR(test_max_abs(d, CANARD_COUNT), LIMIT, TOL);
    for (int i = 0; i < CANARD_COUNT; i++)
        for (int j = 0; j < CANARD_COUNT; j++) CHECK_NEAR(d[i] / d[j], free_d[i] / free_d[j], 1e-5f);
}

static void test_unsaturated_scale_is_one(void)
{
    const float u[3] = {0.05f, -0.03f, 0.02f};
    float pos[CANARD_COUNT], d[CANARD_COUNT];
    to_rad(AIRFRAME_POS_DEG, pos);
    CHECK(mixer_x(u, pos, LIMIT, d) == 1.0f);
    for (int i = 0; i < CANARD_COUNT; i++)
        CHECK_NEAR(d[i], u[2] - (u[0] * cosf(pos[i]) + u[1] * sinf(pos[i])), TOL);
}

static void test_yaw_saturation_scales_uniformly(void)
{
    const float u[3] = {0.0f, 0.6f, 0.0f};
    float pos[CANARD_COUNT], d[CANARD_COUNT];
    to_rad(AIRFRAME_POS_DEG, pos);
    const float scale = mixer_x(u, pos, LIMIT, d);
    CHECK(scale < 1.0f);
    CHECK_NEAR(test_max_abs(d, CANARD_COUNT), LIMIT, TOL);
    for (int i = 0; i < CANARD_COUNT; i++) CHECK_NEAR(d[i], -scale * u[1] * sinf(pos[i]), TOL);
}

static void test_peak_at_the_limit_is_unsaturated(void)
{
    float pos[CANARD_COUNT], d[CANARD_COUNT];
    to_rad(AIRFRAME_POS_DEG, pos);
    const float u[3] = {0.0f, 0.0f, LIMIT};
    CHECK(mixer_x(u, pos, LIMIT, d) == 1.0f);
    for (int i = 0; i < CANARD_COUNT; i++) CHECK(d[i] == LIMIT);
}

static void test_zero_limit_zeroes_every_canard(void)
{
    float pos[CANARD_COUNT], d[CANARD_COUNT];
    to_rad(AIRFRAME_POS_DEG, pos);
    const float u[3] = {0.1f, -0.05f, 0.02f};
    CHECK(mixer_x(u, pos, 0.0f, d) == 0.0f);
    for (int i = 0; i < CANARD_COUNT; i++) CHECK(d[i] == 0.0f);
}

int main(void)
{
    test_roll_command_deflects_all_four_equally();
    test_pitch_yaw_patterns();
    test_saturation_scales_uniformly();
    test_unsaturated_scale_is_one();
    test_yaw_saturation_scales_uniformly();
    test_peak_at_the_limit_is_unsaturated();
    test_zero_limit_zeroes_every_canard();
    return test_report("mixer_x");
}
