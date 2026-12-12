// Drives the flight state machine through a synthetic flight profile and
// checks every transition and the post-apogee logging cutoff.
#include "test_assert.h"
#include <math.h>
#include <stdio.h>

#include "flight/flight_sm.h"
#include "utils/control_rate.h"
#include "utils/mathx.h"

/* Baro publish intervals the driver can produce: ~16.7 Hz and ~94 Hz (10 ms poll,
 * minus one temperature cycle in MS5611_TEMP_EVERY_N). */
#define BARO_DT_SLOW 0.06f
#define BARO_DT_FAST 0.0106f

/* Step the SM n ticks with constant inputs; returns last transition flag. */
static bool step_n(flight_sm_t *sm, int n, float az, float alt, float baro_alt, bool baro_fresh, float dt)
{
    bool t = false;
    for (int i = 0; i < n; i++) {
        flight_sm_input_t in = {
            .az_mps2    = az,
            .alt_m      = alt,
            .baro_alt_m = baro_alt,
            .baro_fresh = baro_fresh,
            .baro_dt_s  = dt,
        };
        t = flight_sm_step(sm, &in);
    }
    return t;
}

/* Fly a constant vertical rate for secs at the control rate, a baro sample published every
 * baro_dt (whole ticks), and return the altitude reached. alt_m and baro_alt_m follow the ramp. */
static float ramp(flight_sm_t *sm, float alt, float rate_mps, float secs, float baro_dt)
{
    const int every = (int)lroundf(baro_dt / CONTROL_DT_S);
    const int n     = (int)lroundf(secs / CONTROL_DT_S);
    for (int i = 1; i <= n; i++) {
        alt += rate_mps * CONTROL_DT_S;
        step_n(sm, 1, 0.0f, alt, alt, i % every == 0, (float)every * CONTROL_DT_S);
    }
    return alt;
}

/* Launch, boost through the confirm window and burn out into FREE_FLIGHT at 200 m,
 * the burnout tick carrying baro_alt. */
static void reach_free_flight(flight_sm_t *sm, float baro_alt)
{
    step_n(sm, sm->cfg.launch_debounce, 20.0f, 0, 0, false, CONTROL_DT_S);
    step_n(sm, (int)sm->cfg.launch_confirm_ticks, 20.0f, 0, 0, false, CONTROL_DT_S);
    step_n(sm, sm->cfg.burnout_debounce, 0.5f, 200.0f, baro_alt, false, CONTROL_DT_S);
}

/* Launch and burn through the confirm window; burnout may be counted from the next tick. */
static void launch_and_boost(flight_sm_t *sm, float dt)
{
    step_n(sm, sm->cfg.launch_debounce, 20.0f, 0, 0, false, dt);
    step_n(sm, (int)sm->cfg.launch_confirm_ticks, 20.0f, 0, 0, false, dt);
}

static void test_full_flight(float dt)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    CHECK(sm.state == FLIGHT_STATE_STANDBY);

    /* Launch: az > 1.5 g must persist launch_debounce ticks. */
    step_n(&sm, cfg.launch_debounce - 1, 20.0f, 0, 0, false, dt);
    CHECK(sm.state == FLIGHT_STATE_STANDBY);
    step_n(&sm, 1, 20.0f, 0, 0, false, dt);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    step_n(&sm, (int)cfg.launch_confirm_ticks, 20.0f, 0, 0, false, dt);

    /* A single low-az tick must not trigger burnout (debounce resets). */
    step_n(&sm, 1, 0.5f, 100, 100, false, dt);
    step_n(&sm, 1, 20.0f, 110, 110, false, dt);
    step_n(&sm, cfg.burnout_debounce - 1, 0.5f, 200, 200, false, dt);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    CHECK(step_n(&sm, 1, 0.5f, 200, 200, false, dt));
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
    CHECK(!step_n(&sm, 1, 0.5f, 200, 200, false, dt));
    CHECK(sm.peak_alt >= 200.0f - 1e-3f);

    /* Coast up at +33 m/s for 6 s - stays in FREE_FLIGHT. */
    float alt = ramp(&sm, 200.0f, 33.3f, 6.0f, dt);
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);

    /* Descend: baro velocity < -1 m/s AND >7.5 m below peak -> FALLING. */
    alt = ramp(&sm, alt, -33.3f, 0.7f, dt);
    CHECK(sm.state == FLIGHT_STATE_FALLING);

    /* Chute: baro velocity recovering above -5 m/s for recovery_debounce. */
    ramp(&sm, alt, 0.0f, 4.0f, dt);
    CHECK(sm.state == FLIGHT_STATE_RECOVERY);

    /* Mission completes exactly post_falling_timeout_ticks after FALLING entry. */
    const uint32_t complete_tick = sm.falling_entry_tick + cfg.post_falling_timeout_ticks;
    step_n(&sm, (int)(complete_tick - sm.tick - 1u), 0.0f, 100.0f, 100.0f, false, dt);
    CHECK(!sm.mission_complete);
    step_n(&sm, 1, 0.0f, 100.0f, 100.0f, false, dt);
    CHECK(sm.mission_complete);
}

static void test_launch_debounce_resets(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    step_n(&sm, cfg.launch_debounce - 1, 20.0f, 0, 0, false, BARO_DT_SLOW);
    step_n(&sm, 1, 5.0f, 0, 0, false, BARO_DT_SLOW); /* dip below threshold */
    step_n(&sm, cfg.launch_debounce - 1, 20.0f, 0, 0, false, BARO_DT_SLOW);
    CHECK(sm.state == FLIGHT_STATE_STANDBY); /* counter restarted */
}

static void test_nan_baro_sample_is_ignored(float dt)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);

    /* Boost + burnout to reach FREE_FLIGHT, then coast up as in a real flight. */
    launch_and_boost(&sm, dt);
    step_n(&sm, cfg.burnout_debounce, 0.5f, 200, 200, false, dt);
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
    float alt = ramp(&sm, 200.0f, 33.3f, 6.0f, dt);

    /* A NaN sample mid-coast must leave the velocity filter usable. */
    step_n(&sm, 1, 0.0f, alt, nanf(""), true, dt);
    CHECK(isfinite(sm.baro_vel_z));

    /* Apogee must still be detected afterwards. */
    ramp(&sm, alt, -33.3f, 0.7f, dt);
    CHECK(sm.state == FLIGHT_STATE_FALLING);
}

/* Baro velocity is independent of the publish cadence. */
static void test_vel_is_cadence_independent(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    float vel[2];
    const float dts[2] = {BARO_DT_SLOW, BARO_DT_FAST};

    for (int i = 0; i < 2; i++) {
        flight_sm_t sm;
        flight_sm_init(&sm, &cfg);
        launch_and_boost(&sm, dts[i]);
        step_n(&sm, cfg.burnout_debounce, 0.5f, 200, 200, false, dts[i]);
        CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
        ramp(&sm, 200.0f, 25.0f, 6.0f, dts[i]);
        vel[i] = sm.baro_vel_z;
    }

    CHECK_NEAR(vel[0], 25.0f, 1.0f);
    CHECK_NEAR(vel[1], 25.0f, 1.0f);
}

/* One control tick with a fresh baro sample. */
static void tick_baro(flight_sm_t *sm, float az, float baro_alt)
{
    flight_sm_input_t in = {.az_mps2    = az,
                            .alt_m      = baro_alt,
                            .baro_alt_m = baro_alt,
                            .baro_fresh = true,
                            .baro_dt_s  = CONTROL_DT_S};
    flight_sm_step(sm, &in);
}

/* A jolt on the pad that trips launch detection is undone once baro and IMU show no climb. */
static void test_false_launch_reverts_to_standby(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    for (int i = 0; i < 100; i++) tick_baro(&sm, GRAVITY, 0.0f);

    for (int i = 0; i < cfg.launch_debounce; i++) tick_baro(&sm, 2.0f * GRAVITY, 0.0f);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    for (uint32_t i = 0; i < cfg.launch_confirm_ticks; i++) tick_baro(&sm, GRAVITY, 0.1f);
    CHECK(sm.state == FLIGHT_STATE_STANDBY);
    CHECK(sm.false_launch_count == 1u);
    CHECK(!sm.launch_confirmed);

    /* The launch debounce restarts from zero after the revert. */
    for (int i = 0; i < cfg.launch_debounce - 1; i++) tick_baro(&sm, 5.0f * GRAVITY, 0.0f);
    CHECK(sm.state == FLIGHT_STATE_STANDBY);
    tick_baro(&sm, 5.0f * GRAVITY, 0.0f);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    CHECK(!sm.launch_confirmed);
}

/* A weak motor (thrust 1.6 g) climbs only metres in the window; the IMU still confirms it. */
static void test_weak_real_launch_is_kept(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    for (int i = 0; i < 100; i++) tick_baro(&sm, GRAVITY, 0.0f);

    const float az = 1.6f * GRAVITY;
    float v = 0.0f, h = 0.0f;
    for (uint32_t i = 0; i < 3u * cfg.launch_confirm_ticks; i++) {
        v += (az - GRAVITY) * CONTROL_DT_S;
        h += v * CONTROL_DT_S;
        tick_baro(&sm, az, h);
    }
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    CHECK(sm.false_launch_count == 0u);
}

/* Without baro data there is nothing to confirm against; the launch stands. */
static void test_launch_without_baro_is_kept(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    step_n(&sm, cfg.launch_debounce, 2.0f * GRAVITY, 0, 0, false, CONTROL_DT_S);
    step_n(&sm, (int)cfg.launch_confirm_ticks + 10, GRAVITY, 0, 0, false, CONTROL_DT_S);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
}

/* A dead barometer cannot hold FREE_FLIGHT (and so the armed controller) past max_coast. */
static void test_coast_timeout_reaches_falling(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    launch_and_boost(&sm, CONTROL_DT_S);
    step_n(&sm, cfg.burnout_debounce, 0.5f, 200, 200, false, CONTROL_DT_S);
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);

    step_n(&sm, (int)cfg.max_coast_ticks - 1, 0.0f, 300, 300, false, CONTROL_DT_S);
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
    step_n(&sm, 1, 0.0f, 300, 300, false, CONTROL_DT_S);
    CHECK(sm.state == FLIGHT_STATE_FALLING);
}

static void test_burn_timeout_reaches_free_flight(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    step_n(&sm, cfg.launch_debounce, 20.0f, 0, 0, false, CONTROL_DT_S);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);

    step_n(&sm, (int)cfg.max_burn_ticks - 1, 20.0f, 100, 100, false, CONTROL_DT_S);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    step_n(&sm, 1, 20.0f, 100, 100, false, CONTROL_DT_S);
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
}

static void test_imu_loss_after_confirm_reaches_free_flight(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    flight_sm_input_t lost = {.az_mps2 = 20.0f, .imu_lost = true, .alt_m = 50.0f, .baro_alt_m = 50.0f};

    step_n(&sm, cfg.launch_debounce, 20.0f, 0, 0, false, CONTROL_DT_S);
    flight_sm_step(&sm, &lost);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION); /* before the confirm tick */

    step_n(&sm, (int)cfg.launch_confirm_ticks, 20.0f, 0, 0, false, CONTROL_DT_S);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    flight_sm_step(&sm, &lost);
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
    CHECK(sm.peak_alt == 50.0f);
}

/* The baro velocity filter starts from the estimator's speed at burnout, not from zero. */
static void test_burnout_seeds_baro_velocity(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    launch_and_boost(&sm, CONTROL_DT_S);
    for (int i = 0; i < cfg.burnout_debounce; i++) {
        flight_sm_input_t in = {.az_mps2 = 0.5f, .alt_m = 150.0f, .baro_alt_m = 150.0f, .vel_z_mps = 77.6f};
        flight_sm_step(&sm, &in);
    }
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
    CHECK_NEAR(sm.baro_vel_z, 77.6f, 1e-3f);
}

static void test_nan_velocity_at_burnout_seeds_zero(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    launch_and_boost(&sm, CONTROL_DT_S);
    for (int i = 0; i < cfg.burnout_debounce; i++) {
        flight_sm_input_t in = {
            .az_mps2 = 0.5f, .alt_m = 150.0f, .baro_alt_m = 150.0f, .vel_z_mps = nanf("")};
        flight_sm_step(&sm, &in);
    }
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
    CHECK(sm.baro_vel_z == 0.0f);
}

/* A NaN baro sample on the burnout tick must not poison the filter that detects apogee. */
static void test_nan_baro_at_burnout_still_finds_apogee(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    reach_free_flight(&sm, nanf(""));
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
    CHECK(!sm.baro_vel_seeded);
    step_n(&sm, 1, 0.0f, 200.0f, nanf(""), true, BARO_DT_SLOW);
    CHECK(!sm.baro_vel_seeded);

    float alt = ramp(&sm, 200.0f, 30.0f, 3.0f, BARO_DT_SLOW);
    ramp(&sm, alt, -30.0f, 1.5f, BARO_DT_SLOW);
    CHECK(sm.state == FLIGHT_STATE_FALLING);
    CHECK_LT((float)(sm.falling_entry_tick - sm.coast_entry_tick), (float)cfg.max_coast_ticks / 2.0f);
}

static void test_nan_baro_on_pad_keeps_pad_altitude(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    tick_baro(&sm, GRAVITY, 5.0f);
    tick_baro(&sm, GRAVITY, nanf(""));
    CHECK(sm.pad_baro_valid);
    CHECK(sm.pad_baro_alt == 5.0f);
}

/* One slow-descent tick between fast ones restarts the recovery debounce. */
static void test_recovery_debounce_restarts(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    reach_free_flight(&sm, 200.0f);
    float alt = ramp(&sm, 200.0f, 30.0f, 3.0f, BARO_DT_SLOW);
    ramp(&sm, alt, -30.0f, 1.5f, BARO_DT_SLOW);
    CHECK(sm.state == FLIGHT_STATE_FALLING);

    /* No fresh baro below: baro_vel_z holds the value set here. */
    sm.baro_vel_z = -2.0f;
    step_n(&sm, cfg.recovery_debounce - 1, 0.0f, 100, 100, false, BARO_DT_SLOW);
    sm.baro_vel_z = -10.0f;
    step_n(&sm, 1, 0.0f, 100, 100, false, BARO_DT_SLOW);
    sm.baro_vel_z = -2.0f;
    step_n(&sm, cfg.recovery_debounce - 1, 0.0f, 100, 100, false, BARO_DT_SLOW);
    CHECK(sm.state == FLIGHT_STATE_FALLING);
    step_n(&sm, 1, 0.0f, 100, 100, false, BARO_DT_SLOW);
    CHECK(sm.state == FLIGHT_STATE_RECOVERY);
}

/* A jolt that dies out before the confirm tick is still judged a false launch, not a burnout. */
static void test_early_burnout_still_faces_launch_confirm(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    for (int i = 0; i < 100; i++) tick_baro(&sm, GRAVITY, 0.0f);

    for (int i = 0; i < cfg.launch_debounce; i++) tick_baro(&sm, 2.0f * GRAVITY, 0.0f);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    const int quiet = (int)SEC_TO_TICKS(0.100f);
    for (int i = 0; i < quiet; i++) tick_baro(&sm, 0.0f, 0.0f);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    for (int i = quiet; i < (int)cfg.launch_confirm_ticks - 1; i++) tick_baro(&sm, 0.0f, 0.0f);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    tick_baro(&sm, 0.0f, 0.0f);
    CHECK(sm.state == FLIGHT_STATE_STANDBY);
    CHECK(sm.false_launch_count == 1u);
}

/* A climbing launch passes the confirm tick and burns out into FREE_FLIGHT. */
static void test_real_launch_reaches_free_flight(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    for (int i = 0; i < 100; i++) tick_baro(&sm, GRAVITY, 0.0f);

    const float az = 5.0f * GRAVITY;
    float v = 0.0f, h = 0.0f;
    for (int i = 0; i < (int)SEC_TO_TICKS(1.5f); i++) {
        v += (az - GRAVITY) * CONTROL_DT_S;
        h += v * CONTROL_DT_S;
        tick_baro(&sm, az, h);
    }
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    for (int i = 0; i < cfg.burnout_debounce; i++) {
        h += v * CONTROL_DT_S;
        tick_baro(&sm, 0.0f, h);
    }
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
    CHECK(sm.false_launch_count == 0u);
}

/* One tick at constant az with a fresh baro sample; v and h carry the integrated climb. */
static void climb_tick(flight_sm_t *sm, float az, float *v, float *h)
{
    *v += (az - GRAVITY) * CONTROL_DT_S;
    *h += *v * CONTROL_DT_S;
    tick_baro(sm, az, *h);
}

/* launch_confirmed rises on the confirm tick of a climbing launch and holds to the end of the flight. */
static void test_launch_confirmed_from_the_confirm_tick(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    for (int i = 0; i < 100; i++) tick_baro(&sm, GRAVITY, 0.0f);
    CHECK(!sm.launch_confirmed);

    const float az = 5.0f * GRAVITY;
    float v = 0.0f, h = 0.0f;
    for (int i = 0; i < cfg.launch_debounce; i++) climb_tick(&sm, az, &v, &h);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    bool early = sm.launch_confirmed;
    for (uint32_t i = 1; i < cfg.launch_confirm_ticks; i++) {
        climb_tick(&sm, az, &v, &h);
        early = early || sm.launch_confirmed;
    }
    CHECK(!early);
    climb_tick(&sm, az, &v, &h);
    CHECK(sm.state == FLIGHT_STATE_ACCELERATION);
    CHECK(sm.launch_confirmed);

    for (int i = 0; i < cfg.burnout_debounce; i++) climb_tick(&sm, 0.0f, &v, &h);
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
    CHECK(sm.launch_confirmed);

    step_n(&sm, (int)cfg.max_coast_ticks, 0.0f, h, h, false, CONTROL_DT_S);
    CHECK(sm.state == FLIGHT_STATE_FALLING);
    CHECK(sm.launch_confirmed);
}

/* Coast to a 400 m peak in FREE_FLIGHT; returns the peak altitude. */
static float coast_to_peak(flight_sm_t *sm, float dt)
{
    launch_and_boost(sm, dt);
    step_n(sm, sm->cfg.burnout_debounce, 0.5f, 200, 200, false, dt);
    CHECK(sm->state == FLIGHT_STATE_FREE_FLIGHT);
    return ramp(sm, 200.0f, 40.0f, 5.0f, dt);
}

/* A slow sink that never drops apogee_alt_drop_m below the peak is not apogee. */
static void test_sink_without_alt_drop_stays_free_flight(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    float alt = coast_to_peak(&sm, BARO_DT_SLOW);
    ramp(&sm, alt, 0.0f, 2.0f, BARO_DT_SLOW);

    ramp(&sm, alt, -2.0f, 3.0f, BARO_DT_SLOW);
    CHECK(sm.baro_vel_z < cfg.apogee_vel_mps);
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
}

/* An altitude drop with baro velocity still above apogee_vel_mps is not apogee. */
static void test_alt_drop_without_sink_stays_free_flight(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    float alt = coast_to_peak(&sm, BARO_DT_SLOW);
    ramp(&sm, alt, 0.0f, 2.0f, BARO_DT_SLOW);

    const float low = alt - 2.0f * cfg.apogee_alt_drop_m;
    step_n(&sm, (int)SEC_TO_TICKS(1.0f), 0.0f, low, alt, true, BARO_DT_SLOW);
    CHECK(sm.baro_vel_z > cfg.apogee_vel_mps);
    CHECK(sm.state == FLIGHT_STATE_FREE_FLIGHT);
}

/* A descent faster than recovery_vel_mps stays FALLING however long it lasts. */
static void test_fast_descent_stays_falling(void)
{
    flight_sm_config_t cfg = flight_sm_config_default();
    flight_sm_t sm;
    flight_sm_init(&sm, &cfg);
    float alt = coast_to_peak(&sm, BARO_DT_SLOW);
    alt       = ramp(&sm, alt, -33.3f, 0.7f, BARO_DT_SLOW);
    CHECK(sm.state == FLIGHT_STATE_FALLING);

    ramp(&sm, alt, -20.0f, 10.0f, BARO_DT_SLOW);
    CHECK(sm.state == FLIGHT_STATE_FALLING);
}

int main(void)
{
    test_full_flight(BARO_DT_SLOW);
    test_full_flight(BARO_DT_FAST);
    test_launch_debounce_resets();
    test_nan_baro_sample_is_ignored(BARO_DT_SLOW);
    test_nan_baro_sample_is_ignored(BARO_DT_FAST);
    test_vel_is_cadence_independent();
    test_false_launch_reverts_to_standby();
    test_weak_real_launch_is_kept();
    test_launch_without_baro_is_kept();
    test_coast_timeout_reaches_falling();
    test_burn_timeout_reaches_free_flight();
    test_imu_loss_after_confirm_reaches_free_flight();
    test_burnout_seeds_baro_velocity();
    test_nan_velocity_at_burnout_seeds_zero();
    test_nan_baro_at_burnout_still_finds_apogee();
    test_nan_baro_on_pad_keeps_pad_altitude();
    test_recovery_debounce_restarts();
    test_early_burnout_still_faces_launch_confirm();
    test_real_launch_reaches_free_flight();
    test_launch_confirmed_from_the_confirm_tick();
    test_sink_without_alt_drop_stays_free_flight();
    test_alt_drop_without_sink_stays_free_flight();
    test_fast_descent_stays_falling();
    return test_report("flight_sm");
}
