#include "flight/flight_core.h"
#include "config/airframe.h"
#include "control/axes.h"
#include "control/qbar.h"
#include "control/tilt_setpoint.h"
#include "flight/estimator_policy.h"
#include "sensor_drivers/mag/mmc5983ma_math.h"
#include "utils/mathx.h"

#include <math.h>

/* 5x the worst publish gap (two polls on a temperature cycle); well inside the estimator's baro blends,
 * so a dead part can drag neither pos Z nor, through its frozen velocity, vel Z. */
#define BARO_MAX_AGE_TICKS SEC_TO_TICKS(0.1f)
/* |B| reference: mean of the first pad samples; later samples must stay within MAG_REF_TOL. */
#define MAG_REF_SAMPLES 100u
#define MAG_REF_TOL     0.3f
/* A mag that has not produced a plausible sample for this long reports FAIL. */
#define MAG_HEALTH_MAX_AGE_TICKS SEC_TO_TICKS(1.0f)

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
    c->datum              = baro_datum_init();
    c->pad_q              = c->est.q;
    c->mag.ticks_since_ok = UINT32_MAX;
    c->baro_ticks_since   = UINT32_MAX;
}

void flight_core_inhibit_control(flight_core_t *c) { ctrl_arm_inhibit(&c->arm); }

/* A new sample against the pad datum; a non-finite or non-positive pressure is dropped here, so every
 * consumer sees a finite altitude. */
static void update_baro(flight_core_t *c, const flight_core_input_t *in)
{
    c->baro_fresh = false;
    c->baro_dt_s  = 0.0f;
    if (c->baro_ticks_since < UINT32_MAX) c->baro_ticks_since++;
    if (!in->baro_new || !isfinite(in->baro_pressure_pa) || !(in->baro_pressure_pa > 0.0f)) return;

    /* Tracking the pad pressure keeps the datum fresh through a long hold. */
    float alt_m;
    if (baro_datum_update(&c->datum, in->baro_pressure_pa, c->sm.state == FLIGHT_STATE_STANDBY, &alt_m)) {
        c->baro_alt_m       = alt_m;
        c->baro_pressure_pa = in->baro_pressure_pa;
        c->baro_temp_c      = in->baro_temp_c;
        c->baro_ticks_since = 0;
        c->baro_fresh       = in->baro_dt_s > 0.0f;
        c->baro_dt_s        = c->baro_fresh ? in->baro_dt_s : 0.0f;
    }
}

static bool baro_recent(const flight_core_t *c) { return c->baro_ticks_since < BARO_MAX_AGE_TICKS; }

/* A nearby magnet or current loop shifts |B| before it saturates; a rejected sample only drops
 * mag valid for this tick, which Mahony treats as gyro-only. */
static void update_mag(flight_core_t *c, const flight_core_input_t *in)
{
    flight_core_mag_t *m = &c->mag;
    m->valid             = false;
    if (in->mag_new) {
        const float b = vec3_norm(in->mag_ut);
        if (m->ref_n < MAG_REF_SAMPLES && c->sm.state == FLIGHT_STATE_STANDBY)
            m->ref_ut += (b - m->ref_ut) / (float)(++m->ref_n);
        else
            m->valid =
                m->ref_n == MAG_REF_SAMPLES && mmc5983ma_magnitude_plausible(b, m->ref_ut, MAG_REF_TOL);
    }
    if (m->valid)
        m->ticks_since_ok = 0;
    else if (m->ticks_since_ok < UINT32_MAX)
        m->ticks_since_ok++;
}

flight_core_health_t flight_core_health(const flight_core_t *c)
{
    return (flight_core_health_t){
        .imu  = !attitude_imu_lost(&c->est),
        .baro = baro_recent(c),
        .mag  = c->mag.ticks_since_ok < MAG_HEALTH_MAX_AGE_TICKS,
    };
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
    e.mag_valid                   = c->mag.valid;
    const estimator_gates_t gates = estimator_gates(c->sm.state, c->est.calib.done);
    e.corrections_inhibited       = gates.corrections_inhibited;
    e.collecting_calib            = gates.collecting_calib;
    e.zupt_active                 = gates.zupt_active;
    e.baro_alt_m                  = c->baro_alt_m;
    /* A dead barometer keeps its last sample; only its age reveals it. */
    e.baro_valid     = baro_recent(c);
    e.baro_vel_z     = c->sm.baro_vel_z;
    e.baro_vel_valid = estimator_baro_vel_valid(c->sm.state, e.baro_valid);
    return e;
}

static void step_state_machine(flight_core_t *c)
{
    /* Without the IMU the estimator's altitude and velocity freeze: fall back to the baro. */
    const bool imu_lost           = attitude_imu_lost(&c->est);
    const flight_sm_input_t sm_in = {
        .az_mps2        = c->est.acc_original[BODY_AXIS_ROLL],
        .imu_lost       = imu_lost,
        .alt_m          = imu_lost ? c->baro_alt_m : c->est.pos[2],
        .baro_alt_m     = c->baro_alt_m,
        .baro_fresh     = c->baro_fresh,
        .baro_dt_s      = c->baro_dt_s,
        .baro_datum_set = c->datum.set,
        .vel_z_mps      = imu_lost ? NAN : c->est.vel[2],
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
    update_baro(c, in);
    update_mag(c, in);

    const attitude_input_t est_in = build_est_input(c, in);
    attitude_update(&c->est, &est_in);

    const flight_state_t prev_state = c->sm.state;
    step_state_machine(c);
    update_maneuver_dir(c, prev_state);

    const ctrl_arm_input_t arm_in = {
        .flight_state     = c->sm.state,
        .launch_confirmed = c->sm.launch_confirmed,
        .alt_m            = c->baro_alt_m,
        .baro_datum_set   = c->datum.set,
    };
    const att_ctrl_mode_t mode = ctrl_arm_step(&c->arm, &arm_in);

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
        .mode       = mode,
        .burnout    = c->sm.state == FLIGHT_STATE_FREE_FLIGHT,
        .dir_w      = {c->dir_w[0], c->dir_w[1]},
    };
    att_ctrl_step(&c->ctrl, &ctrl_in, out->fin_cmd_rad);
    out->lock_open = ctrl_arm_lock_open(&c->arm);
}
