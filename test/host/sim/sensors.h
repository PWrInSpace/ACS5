/* IMU, magnetometer and MS5611 barometer models feeding flight_tick from the 6DOF plant. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "flight/flight_core.h"
#include "plant.h"

#define SENSORS_IMU_HISTORY 16u /* plant substeps kept for the IMU delay */

typedef struct
{
    double gyro_noise_rads, accel_noise_mps2, baro_noise_pa, mag_noise_ut;
    double mag_field_w_ut[3];
    double gyro_bias_rads[3]; /* added to every gyro sample */
    unsigned
        imu_delay_substeps;  /* IMU reads the plant this many recorded substeps back, < SENSORS_IMU_HISTORY */
    uint32_t baro_fail_tick; /* the barometer publishes nothing from this tick on */
    uint32_t seed;
} sensors_config_t;

typedef struct
{
    double specific_force_b[3], w_b[3];
} sensors_imu_t;

typedef enum
{
    SENSORS_BARO_CONVERT_D1,
    SENSORS_BARO_WAIT_D1,
    SENSORS_BARO_WAIT_D2
} sensors_baro_state_t;

typedef struct
{
    sensors_config_t cfg;
    uint32_t rng;
    float mag_ut[3]; /* last magnetometer sample */
    /* MS5611 driver cycle */
    sensors_baro_state_t baro_state;
    unsigned baro_temp_countdown;
    float baro_d1_pa;      /* pressure of the last D1 conversion */
    uint32_t baro_d1_tick; /* tick that D1 was read on */
    float baro_temp_c;
    bool baro_published;
    uint32_t baro_pub_tick; /* D1 read tick of the last published sample */
    float baro_pub_pa, baro_pub_temp_c, baro_pub_dt_s;
    /* IMU delay line, one entry per recorded plant substep */
    sensors_imu_t imu_history[SENSORS_IMU_HISTORY];
    unsigned imu_head, imu_count;
} sensors_t;

/* Gyro 0.06 deg/s RMS, accel 0.008 m/s^2, baro 1.2 Pa, mag 0.04 uT, field {0, 20, -45} uT, no bias, no
   IMU delay, no baro failure, seed 1. */
sensors_config_t sensors_config_default(void);

/* Copies cfg and seeds the generator. */
void sensors_init(sensors_t *s, const sensors_config_t *cfg);

/* Appends the plant's body rate and specific force after a substep to the IMU delay line. */
void sensors_record_imu(sensors_t *s, const plant_t *p);

/* Fills *out for control tick `tick` (counted from the first call, pad included) from the plant state:
   IMU every tick, imu_delay_substeps recorded substeps back once that many are recorded; magnetometer
   and the MS5611 D1/D2 cycle on the flight task's 10 ms polls, the barometer silent from
   baro_fail_tick; pressure and temperature from ISA at site_altitude_m + pos_w[2]. */
void sensors_sample(sensors_t *s, const plant_t *p, double site_altitude_m, uint32_t tick,
                    flight_core_input_t *out);
