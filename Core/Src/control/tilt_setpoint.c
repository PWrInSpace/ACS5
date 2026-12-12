#include "control/tilt_setpoint.h"

#include <math.h>

void tilt_sp_init(tilt_sp_t *t, const float start[2])
{
    *t           = (tilt_sp_t){.s = {start[0], start[1]}, .from = {start[0], start[1]}};
    t->path.done = true;
}

void tilt_sp_goto(tilt_sp_t *t, const float target[2], float max_rate, float max_accel)
{
    const float d[2] = {target[0] - t->s[0], target[1] - t->s[1]};
    const float len  = hypotf(d[0], d[1]);

    t->from[0] = t->s[0];
    t->from[1] = t->s[1];
    if (len > 0.0f) {
        t->dir[0] = d[0] / len;
        t->dir[1] = d[1] / len;
    } else {
        t->dir[0] = t->dir[1] = 0.0f;
    }
    trapezoid_init(&t->path, len, max_rate, max_accel);
}

void tilt_sp_step(tilt_sp_t *t, float dt_s)
{
    trapezoid_step(&t->path, dt_s);
    t->s[0] = t->from[0] + t->dir[0] * t->path.theta;
    t->s[1] = t->from[1] + t->dir[1] * t->path.theta;
}

bool tilt_sp_done(const tilt_sp_t *t) { return t->path.done; }

void tilt_vec_from_axis(const float axis_w[3], float out[2])
{
    const float h = hypotf(axis_w[0], axis_w[1]);
    if (h == 0.0f) {
        out[0] = out[1] = 0.0f;
        return;
    }
    const float k = atan2f(h, axis_w[2]) / h;
    out[0]        = axis_w[0] * k;
    out[1]        = axis_w[1] * k;
}

void tilt_axis_from_vec(const float s[2], float axis_w[3])
{
    const float tilt = hypotf(s[0], s[1]);
    const float k    = (tilt > 0.0f) ? sinf(tilt) / tilt : 1.0f;
    axis_w[0]        = s[0] * k;
    axis_w[1]        = s[1] * k;
    axis_w[2]        = cosf(tilt);
}

void maneuver_dir_w(quat_t q, float body_az_rad, float out[2])
{
    const float v_b[3] = {cosf(body_az_rad), sinf(body_az_rad), 0.0f};
    float v_w[3];
    quat_rotate(q, v_b, v_w);

    const float h = hypotf(v_w[0], v_w[1]);
    if (h < 1e-6f) {
        out[0] = out[1] = 0.0f;
        return;
    }
    out[0] = v_w[0] / h;
    out[1] = v_w[1] / h;
}
