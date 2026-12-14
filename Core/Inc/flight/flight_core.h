/* One HAL-free control tick of the flight pipeline: baro datum, estimator, flight state machine,
 * maneuver direction, arming, dynamic pressure, attitude controller. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "control/att_ctrl.h"
#include "control/mixer_x.h"
#include "filter/attitude.h"
#include "flight/arming.h"
#include "flight/baro_datum.h"
#include "control/qbar.h"
#include "flight/flight_sm.h"
#include "utils/control_rate.h"
#include "utils/quat.h"

/* One MS5611 state step per call; at OSR 4096 a conversion needs 9.04 ms, so
 * 10 ms is the fastest schedulable poll that never finds the ADC busy. */
#define FLIGHT_CORE_BARO_POLL_TICKS HZ_TO_TICKS(100.0f)
/* Matches the MMC5983MA's continuous-measurement rate; polling faster only
 * spends an SPI status transaction to be told the sample has not changed. */
#define FLIGHT_CORE_MAG_POLL_TICKS HZ_TO_TICKS(100.0f)

typedef struct
{
    bool imu_ok;         /* false: accel/gyro are a held stale sample */
    float accel_mps2[3]; /* body frame, after the board remap */
    float gyro_rads[3];
    bool mag_new;    /* a magnetometer sample was read this tick into mag_ut */
    float mag_ut[3]; /* body frame, after the board remap */
    bool baro_new;   /* a sample published this tick: the three fields below */
    float baro_pressure_pa;
    float baro_temp_c;
    float baro_dt_s; /* interval since the previous published sample; 0 = unknown */
} flight_core_input_t;

typedef struct
{
    float fin_cmd_rad[CANARD_COUNT]; /* canard i deflection, docs/aero_format.md sign */
    bool lock_open;                  /* canard lock command */
} flight_core_output_t;

/* Magnetometer plausibility: |B| against a reference learned on the pad. */
typedef struct
{
    float ref_ut;            /* mean |B| of the first pad samples */
    uint32_t ref_n;          /* samples in ref_ut */
    bool valid;              /* a plausible sample arrived this tick */
    uint32_t ticks_since_ok; /* since the last plausible sample; UINT32_MAX = none yet */
} flight_core_mag_t;

/* Per-unit pad health. */
typedef struct
{
    bool imu, baro, mag;
} flight_core_health_t;

typedef struct
{
    attitude_t est;
    flight_sm_t sm;
    ctrl_arm_t arm;
    att_ctrl_t ctrl;
    baro_datum_t datum;
    /* Barometer: the last accepted sample, finite and above the pad datum. */
    float baro_alt_m;
    float baro_pressure_pa;
    float baro_temp_c;
    bool baro_fresh;           /* accepted this tick with a usable publish interval */
    float baro_dt_s;           /* that interval, s */
    uint32_t baro_ticks_since; /* since the last accepted sample; UINT32_MAX = none yet */
    float qbar_pa;             /* 0 = unknown */
    qbar_anchor_t qbar_anchor;
    quat_t pad_q;   /* attitude on the last STANDBY tick */
    float dir_w[2]; /* maneuver direction latched at launch detection */
    flight_core_mag_t mag;
} flight_core_t;

/* Default configs of every module. */
void flight_core_init(flight_core_t *c);

/* Safe mode after a fault reset, possibly in flight: canards neutral and locked, control off. */
void flight_core_inhibit_control(flight_core_t *c);

/* Health of each sensor as of the last tick. */
flight_core_health_t flight_core_health(const flight_core_t *c);

/* One control tick of CONTROL_DT_S. */
void flight_tick(flight_core_t *c, const flight_core_input_t *in, flight_core_output_t *out);
