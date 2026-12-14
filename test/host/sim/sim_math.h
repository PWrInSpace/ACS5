/* Double-precision 3-vectors (double[3]) and quaternions for the host simulator. */
#pragma once

#include <math.h>

#include "utils/control_rate.h"

#define SIM_PI      3.14159265358979323846
#define SIM_DEG2RAD (SIM_PI / 180.0)
#define SIM_TICK_S  (CONTROL_TICK_MS / 1000.0) /* control tick, s */

/* Quaternion {w, x, y, z}, Hamilton product; as in utils/quat.h, q rotates body vectors into world. */
typedef struct
{
    double w, x, y, z;
} dquat_t;

/* v limited to [-limit, limit]; NaN passes through. */
static inline double clamp_abs(double v, double limit) { return v > limit ? limit : v < -limit ? -limit : v; }

static inline double dvec3_dot(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/* out = a x b; out may alias a or b. */
static inline void dvec3_cross(const double a[3], const double b[3], double out[3])
{
    const double r[3] = {
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    };
    out[0] = r[0];
    out[1] = r[1];
    out[2] = r[2];
}

static inline double dvec3_norm(const double a[3]) { return sqrt(dvec3_dot(a, a)); }

static inline dquat_t dquat_mul(dquat_t a, dquat_t b)
{
    return (dquat_t){
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

static inline dquat_t dquat_conj(dquat_t q) { return (dquat_t){q.w, -q.x, -q.y, -q.z}; }

/* q scaled to unit norm; a zero q gives NaN components. */
static inline dquat_t dquat_normalize(dquat_t q)
{
    const double n = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return (dquat_t){q.w / n, q.x / n, q.y / n, q.z / n};
}

/* Rotation by angle_rad (right-handed) about a unit axis. */
static inline dquat_t dquat_from_axis_angle(const double axis[3], double angle_rad)
{
    const double s = sin(0.5 * angle_rad);
    return (dquat_t){cos(0.5 * angle_rad), s * axis[0], s * axis[1], s * axis[2]};
}

/* out = q v q* for a unit q; out may alias v. */
static inline void dquat_rotate(dquat_t q, const double v[3], double out[3])
{
    const dquat_t r = dquat_mul(dquat_mul(q, (dquat_t){0.0, v[0], v[1], v[2]}), dquat_conj(q));
    out[0]          = r.x;
    out[1]          = r.y;
    out[2]          = r.z;
}
