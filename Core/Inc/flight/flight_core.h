/* One HAL-free control tick of the flight pipeline: baro datum, estimator, flight state machine,
 * maneuver direction, arming, dynamic pressure, attitude controller. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "control/att_ctrl.h"
#include "filter/attitude.h"
#include "flight/arming.h"
#include "flight/baro_datum.h"
#include "flight/flight_sm.h"
#include "utils/quat.h"

/* 5x the worst publish gap (two polls on a temperature cycle); well inside the
 * estimator's 0.5 s baro blend, so a dead part cannot drag pos Z. */
#define FLIGHT_CORE_BARO_MAX_AGE_US 100000u

typedef struct
{
    bool     imu_ok;              /* false: accel/gyro are a held stale sample */
    float    accel_mps2[3];       /* body frame, after the board remap */
    float    gyro_rads[3];
    bool     mag_ok;
    float    mag_ut[3];
    bool     baro_new;            /* a sample published this tick: the three fields below */
    float    baro_pressure_pa;
    float    baro_temp_c;
    float    baro_dt_s;           /* interval since the previous published sample; 0 = unknown */
    uint32_t baro_age_us;         /* age of the last published sample; UINT32_MAX = none yet */
} flight_core_input_t;

typedef struct
{
    float fin_cmd_rad[4];         /* canard i deflection, docs/aero_format.md sign */
    bool  lock_open;              /* canard lock command */
} flight_core_output_t;

typedef struct
{
    attitude_t   est;
    flight_sm_t  sm;
    ctrl_arm_t   arm;
    att_ctrl_t   ctrl;
    baro_datum_t datum;
    float baro_alt_m;             /* above the pad datum, last accepted sample */
    float baro_pressure_pa;
    float baro_temp_c;
    float qbar_pa;                /* 0 = unknown */
    quat_t pad_q;                 /* attitude on the last STANDBY tick */
    float dir_w[2];               /* maneuver direction latched at launch detection */
} flight_core_t;

/* Default configs of every module. */
void flight_core_init(flight_core_t *c);

/* One control tick of CONTROL_DT_S. */
void flight_tick(flight_core_t *c, const flight_core_input_t *in, flight_core_output_t *out);
