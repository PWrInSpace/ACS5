#include "flight/flight_core.h"
#include "config/airframe.h"
#include "control/axes.h"
#include "control/qbar.h"
#include "control/tilt_setpoint.h"
#include "flight/estimator_policy.h"
#include "utils/mathx.h"

#include <math.h>

/* Horizon of flight_sm's baro velocity filter: past this its output is frozen. */
#define BARO_VEL_MAX_AGE_US 500000u
/* 5x the worst publish gap (two polls on a temperature cycle); well inside the
 * estimator's 0.5 s baro blend, so a dead part cannot drag pos Z. */
#define BARO_MAX_AGE_US 100000u

void flight_core_init(flight_core_t *c)
{
    *c = (flight_core_t){0};

    const attitude_config_t est_cfg = attitude_config_default();
    attitude_init(&c->est, &est_cfg);
    const flight_sm_config_t sm_cfg = flight_sm_config_default();
    flight_sm_init(&c->sm, &sm_cfg);
    const ctrl_arm_config_t arm_cfg = ctrl_arm_config_default();
    ctrl_arm_init(&c->arm, &arm_cfg);
    const att_ctrl_config_t ctrl_cfg = att_ctrl_config_default();
    att_ctrl_init(&c->ctrl, &ctrl_cfg);
    c->datum = baro_datum_init();
    c->pad_q = c->est.q;
}

typedef struct
{
    bool fresh; /* a sample above the pad datum arrived this tick */
    float dt_s; /* its publish interval; 0 = no usable interval */
} baro_tick_t;

/* Altitude of a new sample against the pad datum. */
static baro_tick_t update_baro(flight_core_t *c, const flight_core_input_t *in)
{
    baro_tick_t b = {0};
    if (!in->baro_new) return b;

    /* Tracking the pad pressure keeps the datum fresh through a long hold. */
    float alt_m;
    if (baro_datum_update(&c->datum, in->baro_pressure_pa, c->sm.state == FLIGHT_STATE_STANDBY, &alt_m)) {
        c->baro_accepted    = true;
        c->baro_alt_m       = alt_m;
        c->baro_pressure_pa = in->baro_pressure_pa;
        c->baro_temp_c      = in->baro_temp_c;
        b.dt_s              = in->baro_dt_s;
        b.fresh             = (in->baro_dt_s > 0.0f);
    }
    return b;
}

static attitude_input_t build_est_input(const flight_core_t *c, const flight_core_input_t *in)
{
    attitude_input_t e = {0};
    for (int i = 0; i < 3; i++) {
        e.accel_mps2[i] = in->accel_mps2[i];
        e.gyro_rads[i]  = in->gyro_rads[i];
        e.mag_ut[i]     = in->mag_ut[i];
    }
    e.imu_valid                   = in->imu_ok;
    e.mag_valid                   = in->mag_ok;
    const estimator_gates_t gates = estimator_gates(c->sm.state, c->est.calib.done);
    e.corrections_inhibited       = gates.corrections_inhibited;
    e.collecting_calib            = gates.collecting_calib;
    e.zupt_active                 = gates.zupt_active;
    e.baro_alt_m                  = c->baro_alt_m;
    /* A dead barometer keeps its last finite sample; only the age reveals it. Every sample after the
       first is accepted, so the published age is the accepted sample's age once one was accepted. */
    e.baro_valid = c->baro_accepted && in->baro_age_us < BARO_MAX_AGE_US;
    e.baro_vel_z = c->sm.baro_vel_z;
    e.baro_vel_valid =
        estimator_baro_vel_valid(c->sm.state, c->datum.set, in->baro_age_us < BARO_VEL_MAX_AGE_US);
    return e;
}

static void step_state_machine(flight_core_t *c, const baro_tick_t *baro)
{
    /* Without the IMU the estimator's altitude and velocity freeze: fall back to the baro. */
    const bool imu_lost           = attitude_imu_lost(&c->est);
    const flight_sm_input_t sm_in = {
        .az_mps2    = c->est.acc_original[BODY_AXIS_ROLL],
        .imu_lost   = imu_lost,
        .alt_m      = imu_lost ? c->baro_alt_m : c->est.pos[2],
        .baro_alt_m = c->baro_alt_m,
        .baro_fresh = baro->fresh,
        .baro_dt_s  = baro->dt_s,
        .vel_z_mps  = imu_lost ? NAN : c->est.vel[2],
    };
    (void)flight_sm_step(&c->sm, &sm_in);
}

/* Latched from the pad attitude: docs/design.md#maneuver-direction */
static void update_maneuver_dir(flight_core_t *c, flight_state_t prev_state)
{
    if (c->sm.state == FLIGHT_STATE_STANDBY)
        c->pad_q = c->est.q;
    else if (prev_state == FLIGHT_STATE_STANDBY)
        maneuver_dir_w(c->pad_q, AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG * DEG2RAD, c->dir_w);
}

void flight_tick(flight_core_t *c, const flight_core_input_t *in, flight_core_output_t *out)
{
    const baro_tick_t baro = update_baro(c, in);

    const attitude_input_t est_in = build_est_input(c, in);
    attitude_update(&c->est, &est_in);

    const flight_state_t prev_state = c->sm.state;
    step_state_machine(c, &baro);
    update_maneuver_dir(c, prev_state);

    const ctrl_arm_input_t arm_in = {
        .flight_state     = c->sm.state,
        .launch_confirmed = c->sm.launch_confirmed,
        .alt_m            = c->baro_alt_m,
        .baro_datum_set   = c->datum.set,
    };
    const bool armed = ctrl_arm_step(&c->arm, &arm_in);

    /* Estimator |v| suffices: vertical is baro-anchored and the vehicle is near
     * vertical through the maneuver. Without the baro, density follows the estimator altitude. */
    c->qbar_pa = qbar_update(&c->qbar_anchor, est_in.baro_valid, c->baro_pressure_pa, c->baro_temp_c,
                             c->est.pos[2], c->est.vel);

    const att_ctrl_input_t ctrl_in = {
        .q          = c->est.q,
        .q_valid    = c->est.q_valid,
        .rate_b     = {c->est.ang_vel[0], c->est.ang_vel[1], c->est.ang_vel[2]},
        .rate_fresh = c->est.rate_fresh,
        .qbar_pa    = c->qbar_pa,
        .armed      = armed,
        .roll_hold  = ctrl_arm_roll_hold(&c->arm),
        .burnout    = c->sm.state == FLIGHT_STATE_FREE_FLIGHT,
        .dir_w      = {c->dir_w[0], c->dir_w[1]},
    };
    att_ctrl_step(&c->ctrl, &ctrl_in, out->fin_cmd_rad);
    out->lock_open  = ctrl_arm_lock_open(&c->arm);
    out->baro_valid = est_in.baro_valid;
}
