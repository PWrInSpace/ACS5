#include "servo_model.h"

#include <math.h>

/* v limited to [-limit, limit]; NaN passes through. */
static double clamp_abs(double v, double limit)
{
    return v > limit ? limit : v < -limit ? -limit : v;
}

void servo_model_step(servo_model_t *m, const float cmd_rad[4], double dt_s)
{
    const double step = m->slew_rads * dt_s;
    const double k = 1.0 - exp(-dt_s / m->tau_s);
    for (int i = 0; i < 4; i++) {
        m->cmd[i] += clamp_abs(clamp_abs(cmd_rad[i], m->max_rad) - m->cmd[i], step);
        m->pos[i] += k * (m->cmd[i] - m->pos[i]);
    }
}
