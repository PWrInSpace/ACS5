/* SRT T75 HV angle->pulse mapping and slew stepping, HAL-free.
 * Datasheet: neutral 1500 us, 90 deg over 1000-2000 us = 11.111 us/deg. */
#pragma once

#include <stdint.h>

#include "config/airframe.h"

#define SERVO_T75_FIN_COUNT  CANARD_COUNT
#define SERVO_T75_US_PER_DEG 11.111f

typedef struct
{
    uint16_t neutral_us[SERVO_T75_FIN_COUNT]; /* per-servo neutral */
    uint16_t min_us[SERVO_T75_FIN_COUNT];
    uint16_t max_us[SERVO_T75_FIN_COUNT];
    int8_t direction_sign[SERVO_T75_FIN_COUNT]; /* +1 or -1 */
    float us_per_deg;
    float max_angle_deg;
    float slew_us_per_ms;
} servo_t75_config_t;

/* Canard bank: airframe.h signs, deflection limit and slew rate. */
servo_t75_config_t servo_t75_config_rocket_default(void);

typedef struct
{
    uint16_t neutral_us;
    uint16_t min_us;
    uint16_t max_us;
    int8_t direction_sign; /* +1 or -1 */
    float us_per_deg;
} servo_t75_limits_t;

/* Clamp deg to +/-max_angle_deg, apply direction, then clamp the result to
 * [min_us, max_us] last - output is always inside the hard limits. */
uint16_t servo_t75_angle_to_pulse_us(float deg, const servo_t75_limits_t *lim, float max_angle_deg);

/* Limits of fin i of cfg. */
servo_t75_limits_t servo_t75_limits(const servo_t75_config_t *cfg, int i);

/* Deflection a pulse commands, inverse of servo_t75_angle_to_pulse_us inside the limits. */
float servo_t75_pulse_to_deg(uint16_t pulse_us, const servo_t75_limits_t *lim);

/* Move current one tick toward target, bounded by us_per_ms*dt_ms; never overshoots. */
uint16_t servo_t75_slew_step(uint16_t current, uint16_t target, float us_per_ms, uint32_t dt_ms);
