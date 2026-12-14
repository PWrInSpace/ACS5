// flight_tick on a synthetic vertical flight: estimator, flight state machine, maneuver direction,
// arming, dynamic pressure and the attitude controller, as the flight task runs them.
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "test_assert.h"

#include "sim/atmos.h"

#include "control/qbar.h"
#include "flight/flight_core.h"
#include "utils/control_rate.h"
#include "utils/mathx.h"
#include "utils/quat.h"

#define BARO_EVERY        5    /* 100 Hz baro publishes */
#define BOOST_SF_G        5.0f /* specific force during boost, g */
#define DRAG_G            0.3f /* specific force during coast, g (aft) */
#define JOLT_SF_G         2.0f /* a knock on the pad, over the launch threshold */
#define PAD_T_C           15.0f
#define PAD_S             21.0f             /* covers the 20 s gravity calibration */
#define QUARTER_TURN_RADS (90.0f * DEG2RAD) /* turns a quarter in 1 s */

/* ISA static pressure h above a sea-level pad, Pa. */
static float isa_pressure(float h)
{
    atmos_t a = {0};
    CHECK(atmos_isa(h, &a));
    return (float)a.p_pa;
}

typedef struct
{
    flight_core_t c;
    flight_core_output_t out;
    float h, v;                   /* truth altitude AGL and vertical speed */
    int k;                        /* tick */
    int baro_last_k;              /* tick of the last baro publish; -1 = none */
    int k_confirm, k_hold, k_arm; /* first tick of launch confirmation, ROLL_HOLD, ARMED; -1 = not yet */
    int lock_mismatch;            /* ticks with lock_open != (state != STANDBY) */
    int fins_before_hold;         /* ticks before ROLL_HOLD or ARMED with a nonzero canard command */
    int fins_in_hold;             /* ticks in ROLL_HOLD with a nonzero canard command */
    bool fins_moved;              /* a nonzero canard command on some tick */
    bool imu_dead;                /* feed imu_ok = false */
    bool baro_dead;               /* publish no more baro samples */
    bool baro_bad;                /* publish baro_bad_pa instead of the truth */
    float baro_bad_pa;
    bool mag_on;     /* feed mag_ut on every magnetometer poll */
    float mag_ut[3]; /* body-frame field fed while mag_on */
} sim_t;

static void sim_init(sim_t *s)
{
    *s = (sim_t){.baro_last_k = -1, .k_confirm = -1, .k_hold = -1, .k_arm = -1};
    flight_core_init(&s->c);
}

static void observe(sim_t *s)
{
    const flight_core_t *c = &s->c;
    if (s->k_confirm < 0 && c->sm.launch_confirmed) s->k_confirm = s->k;
    if (s->k_hold < 0 && c->ctrl.phase == ATT_CTRL_ROLL_HOLD) s->k_hold = s->k;
    if (s->k_arm < 0 && c->arm.state == CTRL_ARM_ARMED) s->k_arm = s->k;
    if (s->out.lock_open != (c->sm.state != FLIGHT_STATE_STANDBY)) s->lock_mismatch++;
    bool moved = false;
    for (int i = 0; i < CANARD_COUNT; i++) moved |= s->out.fin_cmd_rad[i] != 0.0f;
    if (moved) s->fins_moved = true;
    if (moved && s->k_hold < 0 && s->k_arm < 0) s->fins_before_hold++;
    if (moved && c->ctrl.phase == ATT_CTRL_ROLL_HOLD) s->fins_in_hold++;
}

/* One control tick of a vertical vehicle: specific force sf_z along body +Z, rate_z about it. */
static void tick(sim_t *s, float sf_z, float rate_z)
{
    flight_core_input_t in = {.imu_ok = !s->imu_dead};
    in.accel_mps2[2]       = sf_z;
    in.gyro_rads[2]        = rate_z;
    if (s->mag_on && s->k % (int)FLIGHT_CORE_MAG_POLL_TICKS == 0) {
        in.mag_new = true;
        for (int i = 0; i < 3; i++) in.mag_ut[i] = s->mag_ut[i];
    }
    if (s->k % BARO_EVERY == 0 && !s->baro_dead) {
        in.baro_new         = true;
        in.baro_pressure_pa = s->baro_bad ? s->baro_bad_pa : isa_pressure(s->h);
        in.baro_temp_c      = PAD_T_C;
        in.baro_dt_s        = s->baro_last_k < 0 ? 0.0f : (float)(s->k - s->baro_last_k) * CONTROL_DT_S;
        s->baro_last_k      = s->k;
    }
    flight_tick(&s->c, &in, &s->out);
    observe(s);
    s->k++;
}

static void pad(sim_t *s, float seconds, float rate_z)
{
    for (uint32_t i = 0; i < SEC_TO_TICKS(seconds); i++) tick(s, GRAVITY, rate_z);
}

/* Over the launch threshold long enough to be detected, with no climb. */
static void jolt(sim_t *s)
{
    for (uint32_t i = 0; i < SEC_TO_TICKS(0.1f); i++) tick(s, JOLT_SF_G * GRAVITY, 0.0f);
}

static void boost(sim_t *s, float seconds, float rate_z)
{
    for (uint32_t i = 0; i < SEC_TO_TICKS(seconds); i++) {
        s->v += (BOOST_SF_G - 1.0f) * GRAVITY * CONTROL_DT_S;
        s->h += s->v * CONTROL_DT_S;
        tick(s, BOOST_SF_G * GRAVITY, rate_z);
    }
}

static void coast(sim_t *s, float seconds)
{
    for (uint32_t i = 0; i < SEC_TO_TICKS(seconds); i++) {
        s->v += -(1.0f + DRAG_G) * GRAVITY * CONTROL_DT_S;
        s->h += s->v * CONTROL_DT_S;
        tick(s, -DRAG_G * GRAVITY, 0.0f);
    }
}

/* Pad, a knock that is undone as a false launch, pad, then a real boost and coast. */
static void fly_with_false_launch(sim_t *s)
{
    pad(s, PAD_S, 0.0f);
    jolt(s);
    pad(s, 2.0f, 0.0f);
    CHECK(s->c.sm.state == FLIGHT_STATE_STANDBY);
    CHECK(s->c.sm.false_launch_count == 1u);
    CHECK(s->c.arm.state == CTRL_ARM_PREARM);
    CHECK(!s->out.lock_open);
    boost(s, 2.0f, 0.0f);
    coast(s, 1.0f);
    CHECK(s->c.sm.state == FLIGHT_STATE_FREE_FLIGHT);
}

static sim_t g_sim, g_sim_b, g_sim_c;

static void test_boost_velocity_and_qbar_track_truth(void)
{
    sim_t *s = &g_sim;
    sim_init(s);

    pad(s, PAD_S, 0.0f);
    CHECK(s->c.sm.state == FLIGHT_STATE_STANDBY);
    CHECK(s->c.est.q_valid);
    CHECK(flight_core_health(&s->c).baro);

    boost(s, 2.0f, 0.0f);
    CHECK(s->c.sm.state == FLIGHT_STATE_ACCELERATION);
    const float v_burnout_true = s->v;
    const float v_burnout_est  = s->c.est.vel[2];

    coast(s, 0.5f);
    const float v_true[3]   = {0.0f, 0.0f, s->v};
    qbar_anchor_t anchor    = {0};
    const float q_half_true = qbar_update(&anchor, true, isa_pressure(s->h), PAD_T_C, s->h, v_true);
    const float q_half_est  = s->c.qbar_pa;
    coast(s, 0.5f);
    CHECK(s->c.sm.state == FLIGHT_STATE_FREE_FLIGHT);

    CHECK_NEAR(v_burnout_est, v_burnout_true, 0.03f * v_burnout_true);
    /* In coast the estimate leans toward the baro velocity, which lags by baro_vel_tau_s times
     * the deceleration: about 4 m/s (7 %) here, 9 % in qbar. */
    CHECK_NEAR(s->c.est.vel[2], s->v, 0.1f * s->v);
    CHECK_NEAR(q_half_est, q_half_true, 0.12f * q_half_true);
}

static void test_lock_and_fins_through_false_launch(void)
{
    sim_t *s = &g_sim;
    sim_init(s);
    fly_with_false_launch(s);
    CHECK(s->lock_mismatch == 0);
    CHECK(s->out.lock_open);
    CHECK(s->k_arm >= 0);
    CHECK(s->fins_before_hold == 0);
    CHECK(s->fins_moved);
}

/* A roll rate in boost: the canards stay neutral until the lock clears, then roll hold drives them. */
static void test_roll_hold_moves_canards_before_arming(void)
{
    sim_t *s = &g_sim;
    sim_init(s);
    pad(s, PAD_S, 0.0f);
    boost(s, 2.0f, 0.5f);
    CHECK(s->k_hold >= 0);
    CHECK(s->k_arm > s->k_hold);
    CHECK(s->fins_before_hold == 0);
    CHECK(s->fins_in_hold > 0);
}

/* After the barometer dies in coast, dynamic pressure follows the estimator and stays near truth. */
static void test_qbar_tracks_truth_after_baro_loss(void)
{
    sim_t *s = &g_sim;
    sim_init(s);
    pad(s, PAD_S, 0.0f);
    boost(s, 2.0f, 0.0f);
    coast(s, 0.5f);
    s->baro_dead = true;
    coast(s, 1.0f);
    CHECK(!flight_core_health(&s->c).baro);

    const float v_true[3] = {0.0f, 0.0f, s->v};
    qbar_anchor_t anchor  = {0};
    const float q_true    = qbar_update(&anchor, true, isa_pressure(s->h), PAD_T_C, s->h, v_true);
    printf("  qbar 1 s after baro loss: %.0f Pa, truth %.0f Pa\n", (double)s->c.qbar_pa, (double)q_true);
    /* The coast baro-velocity lag at the loss carries over: about 6 % in |v|, 13 % in qbar. */
    CHECK_NEAR(s->c.qbar_pa, q_true, 0.15f * q_true);
}

static void test_arms_after_confirm(void)
{
    sim_t *s = &g_sim;
    sim_init(s);
    pad(s, PAD_S, 0.0f);
    boost(s, 2.0f, 0.0f);
    CHECK(s->k_confirm >= 0);
    CHECK(s->k_arm >= 0);
    CHECK(s->k_arm >= s->k_confirm);
}

static void test_imu_loss_after_arming_aborts(void)
{
    sim_t *s = &g_sim;
    sim_init(s);
    pad(s, PAD_S, 0.0f);
    boost(s, 1.5f, 0.0f);
    CHECK(s->c.arm.state == CTRL_ARM_ARMED);
    CHECK(s->c.ctrl.phase != ATT_CTRL_ABORT);

    /* shorter than the estimator's IMU staleness limit: q stays valid, only the rate is stale */
    s->imu_dead = true;
    boost(s, 0.05f, 0.0f);
    CHECK(s->c.est.q_valid);
    CHECK(s->c.ctrl.phase == ATT_CTRL_ABORT);
    boost(s, 0.2f, 0.0f);
    for (int i = 0; i < CANARD_COUNT; i++) CHECK(s->out.fin_cmd_rad[i] == 0.0f);
}

static void test_imu_loss_in_boost_reaches_falling_on_baro(void)
{
    sim_t *s = &g_sim;
    sim_init(s);
    pad(s, PAD_S, 0.0f);
    boost(s, 1.5f, 0.0f);
    CHECK(s->c.sm.state == FLIGHT_STATE_ACCELERATION);

    s->imu_dead = true;
    boost(s, 0.5f, 0.0f);
    CHECK(s->c.sm.state == FLIGHT_STATE_FREE_FLIGHT);

    int k_apogee = -1;
    while (s->c.sm.state == FLIGHT_STATE_FREE_FLIGHT && s->k < 60 * (int)CONTROL_LOOP_HZ) {
        coast(s, CONTROL_DT_S);
        if (k_apogee < 0 && s->v <= 0.0f) k_apogee = s->k;
    }
    CHECK(s->c.sm.state == FLIGHT_STATE_FALLING);
    CHECK(k_apogee >= 0);
    CHECK_LT((float)(s->k - k_apogee) * CONTROL_DT_S, 3.0f);
}

/* A core inhibited after a fault reset flies with the lock closed and the canards neutral. */
static void test_inhibited_core_keeps_canards_neutral_and_locked(void)
{
    sim_t *s = &g_sim;
    sim_init(s);
    flight_core_inhibit_control(&s->c);
    pad(s, PAD_S, 0.0f);
    boost(s, 2.0f, 0.5f);
    coast(s, 1.0f);
    CHECK(s->c.sm.state == FLIGHT_STATE_FREE_FLIGHT);
    CHECK(s->c.sm.launch_confirmed);
    CHECK(!s->out.lock_open);
    CHECK(!s->fins_moved);
    CHECK(s->c.arm.state == CTRL_ARM_PREARM);
    CHECK(s->c.ctrl.phase == ATT_CTRL_IDLE);
}

/* The pad |B| becomes the reference; a field far off it is withheld from the estimator and reported FAIL. */
static void test_mag_gate_learns_the_pad_field_and_rejects_a_shifted_one(void)
{
    sim_t *s = &g_sim;
    sim_init(s);
    s->mag_on    = true;
    s->mag_ut[0] = 20.0f;
    s->mag_ut[2] = -40.0f;
    CHECK(!flight_core_health(&s->c).mag);

    pad(s, PAD_S, 0.0f);
    CHECK_NEAR(s->c.mag.ref_ut, hypotf(20.0f, 40.0f), 1e-3f);
    CHECK(s->c.mag.ticks_since_ok < FLIGHT_CORE_MAG_POLL_TICKS);
    CHECK(flight_core_health(&s->c).mag);

    for (int i = 0; i < 3; i++) s->mag_ut[i] *= 1.5f;
    pad(s, 0.5f, 0.0f);
    CHECK(s->c.mag.ticks_since_ok >= SEC_TO_TICKS(0.5f) - FLIGHT_CORE_MAG_POLL_TICKS);
    CHECK(flight_core_health(&s->c).mag);
    pad(s, 0.6f, 0.0f);
    CHECK(!flight_core_health(&s->c).mag);

    for (int i = 0; i < 3; i++) s->mag_ut[i] /= 1.5f;
    pad(s, 0.1f, 0.0f);
    CHECK(s->c.mag.ticks_since_ok < FLIGHT_CORE_MAG_POLL_TICKS);
    CHECK(flight_core_health(&s->c).mag);
}

/* A non-finite or non-positive pressure is dropped at the input: the datum and altitude stay finite. */
static void test_bad_baro_samples_are_rejected_at_the_input(void)
{
    static const float bad_pa[] = {NAN, INFINITY, 0.0f, -100.0f};
    for (size_t i = 0; i < sizeof bad_pa / sizeof bad_pa[0]; i++) {
        sim_t *s = &g_sim;
        sim_init(s);
        pad(s, PAD_S, 0.0f);
        const float pad_pa = s->c.datum.pad_pa;
        CHECK(flight_core_health(&s->c).baro);

        s->baro_bad    = true;
        s->baro_bad_pa = bad_pa[i];
        pad(s, 0.2f, 0.0f);
        CHECK(s->c.datum.pad_pa == pad_pa);
        CHECK(isfinite(s->c.baro_alt_m));
        CHECK(isfinite(s->c.est.pos[2]));
        CHECK(!flight_core_health(&s->c).baro);

        s->baro_bad = false;
        pad(s, 0.1f, 0.0f);
        CHECK(flight_core_health(&s->c).baro);
    }
}

static float azimuth_deg(const float d[2]) { return atan2f(d[1], d[0]) * RAD2DEG; }

static void test_direction_latched_from_pad(void)
{
    static const float z_axis[3] = {0.0f, 0.0f, 1.0f};

    sim_t *still = &g_sim;
    sim_init(still);
    pad(still, PAD_S + 1.5f, 0.0f);
    boost(still, 1.5f, 0.0f);

    sim_t *turned_on_pad = &g_sim_b;
    sim_init(turned_on_pad);
    pad(turned_on_pad, PAD_S, 0.0f);
    pad(turned_on_pad, 1.0f, QUARTER_TURN_RADS);
    pad(turned_on_pad, 0.5f, 0.0f);
    boost(turned_on_pad, 1.5f, 0.0f);

    sim_t *turned_in_flight = &g_sim_c;
    sim_init(turned_in_flight);
    pad(turned_in_flight, PAD_S + 1.5f, 0.0f);
    boost(turned_in_flight, 0.5f, 0.0f);
    CHECK(turned_in_flight->c.sm.state == FLIGHT_STATE_ACCELERATION);
    boost(turned_in_flight, 1.0f, QUARTER_TURN_RADS);
    CHECK_NEAR(quat_twist_angle(turned_in_flight->c.est.q, z_axis) * RAD2DEG, 90.0f, 2.0f);

    const float az_still  = azimuth_deg(still->c.dir_w);
    const float az_pad    = azimuth_deg(turned_on_pad->c.dir_w);
    const float az_flight = azimuth_deg(turned_in_flight->c.dir_w);
    CHECK_NEAR(hypotf(still->c.dir_w[0], still->c.dir_w[1]), 1.0f, 1e-3f);
    CHECK_NEAR(hypotf(turned_on_pad->c.dir_w[0], turned_on_pad->c.dir_w[1]), 1.0f, 1e-3f);
    CHECK_NEAR(az_pad - az_still, 90.0f, 2.0f);
    CHECK_NEAR(az_flight - az_still, 0.0f, 2.0f);
}

int main(void)
{
    test_boost_velocity_and_qbar_track_truth();
    test_lock_and_fins_through_false_launch();
    test_roll_hold_moves_canards_before_arming();
    test_qbar_tracks_truth_after_baro_loss();
    test_arms_after_confirm();
    test_imu_loss_after_arming_aborts();
    test_imu_loss_in_boost_reaches_falling_on_baro();
    test_direction_latched_from_pad();
    test_inhibited_core_keeps_canards_neutral_and_locked();
    test_mag_gate_learns_the_pad_field_and_rejects_a_shifted_one();
    test_bad_baro_samples_are_rejected_at_the_input();
    return test_report("flight_pipeline");
}
