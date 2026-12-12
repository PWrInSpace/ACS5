/* IMU, magnetometer and MS5611 barometer models feeding flight_tick from the 6DOF plant. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "flight/flight_core.h"
#include "plant.h"

#define SENSORS_IMU_DELAY_MAX 8u  /* ticks */

typedef struct {
    double gyro_bias_rads[3], gyro_noise_rads, accel_noise_mps2, baro_noise_pa, mag_noise_ut;
    double mag_field_w_ut[3];
    unsigned imu_delay_ticks;   /* 0..SENSORS_IMU_DELAY_MAX */
    uint32_t seed;
} sensors_config_t;

typedef struct { float accel_mps2[3], gyro_rads[3]; } sensors_imu_t;

typedef enum { SENSORS_BARO_CONVERT_D1, SENSORS_BARO_WAIT_D1, SENSORS_BARO_WAIT_D2 } sensors_baro_state_t;

typedef struct {
    sensors_config_t cfg;
    uint32_t rng;
    sensors_imu_t imu_ring[SENSORS_IMU_DELAY_MAX + 1];
    unsigned imu_head;           /* slot of the newest sample */
    bool imu_primed;
    bool mag_seen;
    float mag_ut[3];             /* last magnetometer sample */
    /* MS5611 driver cycle */
    sensors_baro_state_t baro_state;
    unsigned baro_temp_countdown;
    float baro_d1_pa;            /* pressure of the last D1 conversion */
    uint32_t baro_d1_tick;       /* tick that D1 was read on */
    float baro_temp_c;
    bool baro_published;
    uint32_t baro_pub_tick;      /* D1 read tick of the last published sample */
    float baro_pub_pa, baro_pub_temp_c, baro_pub_dt_s;
} sensors_t;

/* Gyro 0.06 deg/s RMS, no bias, accel 0.02 m/s^2, baro 1.2 Pa, mag 0.04 uT, field {0, 20, -45} uT,
   no IMU delay, seed 1. */
sensors_config_t sensors_config_default(void);

/* Copies cfg (imu_delay_ticks clamped to SENSORS_IMU_DELAY_MAX) and seeds the generator. */
void sensors_init(sensors_t *s, const sensors_config_t *cfg);

/* Fills *out for control tick `tick` (counted from the first call, pad included) from the plant
   state: IMU every tick, delayed by imu_delay_ticks; magnetometer and the MS5611 D1/D2 cycle on the
   flight task's 10 ms polls; pressure and temperature from ISA at site_altitude_m + pos_w[2]. */
void sensors_sample(sensors_t *s, const plant_t *p, double site_altitude_m, uint32_t tick,
                    flight_core_input_t *out);
