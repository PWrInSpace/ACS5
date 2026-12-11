// Tilt setpoint generator for the pitch-over maneuver.
// Anchor: 10 deg at 40 deg/s, 160 deg/s^2 is a triangle profile of 0.5 s (peak rate 40 deg/s at 0.25 s).
#include "test_assert.h"
#include <math.h>
#include <stdio.h>

#include "control/tilt_setpoint.h"
#include "utils/control_rate.h"
#include "utils/mathx.h"
#include "utils/quat.h"

#define DT       CONTROL_DT_S
#define TILT     (10.0f * DEG2RAD)
#define MAX_RATE (40.0f * DEG2RAD)
#define MAX_ACC  (160.0f * DEG2RAD)

static float norm2(const float v[2]) { return hypotf(v[0], v[1]); }

static quat_t axis_angle(float x, float y, float z, float angle)
{
    float s = sinf(angle * 0.5f);
    return (quat_t){cosf(angle * 0.5f), x * s, y * s, z * s};
}

static void test_axis_vec_round_trip(void)
{
    const float tilts_deg[] = {0.0f, 10.0f, 80.0f};
    const float azims_deg[] = {0.0f, 30.0f, 135.0f, 210.0f, 300.0f};

    for (unsigned i = 0; i < sizeof tilts_deg / sizeof tilts_deg[0]; i++) {
        for (unsigned j = 0; j < sizeof azims_deg / sizeof azims_deg[0]; j++) {
            float tilt = tilts_deg[i] * DEG2RAD, az = azims_deg[j] * DEG2RAD;
            float a[3] = {sinf(tilt) * cosf(az), sinf(tilt) * sinf(az), cosf(tilt)};
            float s[2], back[3];

            tilt_vec_from_axis(a, s);
            CHECK_NEAR(s[0], tilt * cosf(az), 1e-6f);   /* points where the nose leans */
            CHECK_NEAR(s[1], tilt * sinf(az), 1e-6f);

            tilt_axis_from_vec(s, back);
            CHECK_NEAR(back[0], a[0], 1e-6f);
            CHECK_NEAR(back[1], a[1], 1e-6f);
            CHECK_NEAR(back[2], a[2], 1e-6f);
        }
    }

    const float up[3] = {0.0f, 0.0f, 1.0f};
    float s[2] = {1.0f, 1.0f};
    tilt_vec_from_axis(up, s);
    CHECK(s[0] == 0.0f && s[1] == 0.0f);
}

static void test_init_holds_start(void)
{
    const float start[2] = {0.05f, -0.02f};
    tilt_sp_t t;
    tilt_sp_init(&t, start);
    CHECK(tilt_sp_done(&t));

    for (int i = 0; i < 10; i++) tilt_sp_step(&t, DT);
    CHECK(t.s[0] == start[0] && t.s[1] == start[1]);
    CHECK(tilt_sp_done(&t));
}

static void test_goto_reaches_target_in_time(void)
{
    const float zero[2]   = {0.0f, 0.0f};
    const float target[2] = {TILT * cosf(30.0f * DEG2RAD), TILT * sinf(30.0f * DEG2RAD)};
    tilt_sp_t t;
    tilt_sp_init(&t, zero);
    tilt_sp_goto(&t, target, MAX_RATE, MAX_ACC);
    CHECK(!tilt_sp_done(&t));

    int   ticks    = 0;
    float prev_mag = 0.0f;
    while (!tilt_sp_done(&t) && ticks < (int)SEC_TO_TICKS(5.0f)) {
        tilt_sp_step(&t, DT);
        ticks++;
        float mag = norm2(t.s);
        CHECK(mag >= prev_mag);
        CHECK(mag <= TILT + 1e-6f);
        prev_mag = mag;
    }

    CHECK(tilt_sp_done(&t));
    CHECK(ticks <= (int)SEC_TO_TICKS(0.5f) + 2);
    CHECK_NEAR(t.s[0], target[0], 1e-6f);
    CHECK_NEAR(t.s[1], target[1], 1e-6f);
}

static void test_retarget_mid_path_without_jump(void)
{
    const float zero[2]  = {0.0f, 0.0f};
    const float first[2] = {TILT * cosf(30.0f * DEG2RAD), TILT * sinf(30.0f * DEG2RAD)};
    const float seconds[][2] = {
        {0.0f, 0.0f},
        {TILT * cosf(120.0f * DEG2RAD), TILT * sinf(120.0f * DEG2RAD)},
        {-TILT, 0.0f},
    };
    const int switch_tick = (int)SEC_TO_TICKS(0.25f);

    for (unsigned k = 0; k < sizeof seconds / sizeof seconds[0]; k++) {
        tilt_sp_t t;
        tilt_sp_init(&t, zero);
        tilt_sp_goto(&t, first, MAX_RATE, MAX_ACC);

        float prev[2] = {t.s[0], t.s[1]};
        for (int i = 0; i < (int)SEC_TO_TICKS(5.0f); i++) {
            if (i == switch_tick) tilt_sp_goto(&t, seconds[k], MAX_RATE, MAX_ACC);
            if (i > switch_tick && tilt_sp_done(&t)) break;
            tilt_sp_step(&t, DT);
            float ds[2] = {t.s[0] - prev[0], t.s[1] - prev[1]};
            CHECK(norm2(ds) <= MAX_RATE * DT + 1e-6f);
            prev[0] = t.s[0];
            prev[1] = t.s[1];
        }

        CHECK(tilt_sp_done(&t));
        CHECK_NEAR(t.s[0], seconds[k][0], 1e-6f);
        CHECK_NEAR(t.s[1], seconds[k][1], 1e-6f);
    }
}

static void test_maneuver_dir(void)
{
    float d[2];

    maneuver_dir_w(quat_identity(), 0.0f, d);
    CHECK_NEAR(d[0], 1.0f, 1e-6f);
    CHECK_NEAR(d[1], 0.0f, 1e-6f);

    maneuver_dir_w(quat_identity(), PI_F / 2.0f, d);
    CHECK_NEAR(d[0], 0.0f, 1e-6f);
    CHECK_NEAR(d[1], 1.0f, 1e-6f);

    maneuver_dir_w(axis_angle(0.0f, 0.0f, 1.0f, PI_F / 2.0f), 0.0f, d);
    CHECK_NEAR(d[0], 0.0f, 1e-6f);
    CHECK_NEAR(d[1], 1.0f, 1e-6f);

    /* Tilted 30 deg about world +X: body +Y keeps a world-horizontal part along +y. */
    maneuver_dir_w(axis_angle(1.0f, 0.0f, 0.0f, 30.0f * DEG2RAD), PI_F / 2.0f, d);
    CHECK_NEAR(d[0], 0.0f, 1e-6f);
    CHECK_NEAR(d[1], 1.0f, 1e-6f);

    /* Body +X turned straight down: no horizontal direction. */
    maneuver_dir_w(axis_angle(0.0f, 1.0f, 0.0f, PI_F / 2.0f), 0.0f, d);
    CHECK(d[0] == 0.0f && d[1] == 0.0f);
}

int main(void)
{
    test_axis_vec_round_trip();
    test_init_holds_start();
    test_goto_reaches_target_in_time();
    test_retarget_mid_path_without_jump();
    test_maneuver_dir();
    return test_report("tilt_setpoint");
}
