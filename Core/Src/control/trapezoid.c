#include "control/trapezoid.h"
#include "utils/mathx.h"
#include <math.h>

void trapezoid_init(trapezoid_t *p, float target, float max_rate, float max_accel)
{
    *p = (trapezoid_t){0};
    p->target    = target;
    p->max_rate  = max_rate;
    p->max_accel = max_accel;
}

void trapezoid_step(trapezoid_t *p, float dt_s)
{
    if (p->done || dt_s <= 0.0f) return;

    float remaining = p->target - p->theta;
    float dir       = (remaining >= 0.0f) ? 1.0f : -1.0f;

    /* Chase the rate that brakes to zero exactly at the target (v = sqrt(2*a*d));
     * the accel-limited slew toward it traces the trapezoid. */
    float stop_rate = sqrtf(2.0f * p->max_accel * fabsf(remaining));
    float rate_des  = dir * fminf(stop_rate, p->max_rate);
    float step      = p->max_accel * dt_s;

    p->rate   = clampf(rate_des, p->rate - step, p->rate + step);
    p->theta += p->rate * dt_s;

    /* Discrete integration can land a hair past the target; clamping keeps
     * the setpoint monotonic and stops dir from flipping. */
    if ((dir > 0.0f && p->theta > p->target) ||
        (dir < 0.0f && p->theta < p->target))
        p->theta = p->target;

    /* The snap makes the terminating tick the one place the setpoint rate may move
     * by more than max_accel*dt_s (up to 1e-3 rad/s extra). */
    if (fabsf(p->target - p->theta) < 0.005f && fabsf(p->rate) < 1e-3f) {
        p->theta = p->target;
        p->rate  = 0.0f;
        p->done  = true;
    }
}
