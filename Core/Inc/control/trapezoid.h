#pragma once

#include <stdbool.h>

/* Rate- and acceleration-limited setpoint ramp from theta to target, ending at rest;
 * a bare step would saturate the canards. */
typedef struct
{
    float target;      /* rad */
    float max_rate;    /* rad/s */
    float max_accel;   /* rad/s^2 */
    float theta;       /* current setpoint, rad; 0 after init */
    float rate;        /* current setpoint rate, rad/s (feedforward) */
    bool  done;
} trapezoid_t;

void trapezoid_init(trapezoid_t *p, float target, float max_rate, float max_accel);

/* Advances the setpoint by dt_s; no-op once done or for dt_s <= 0. */
void trapezoid_step(trapezoid_t *p, float dt_s);
