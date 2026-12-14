#pragma once

#include <math.h>
#include <stdbool.h>

/* Pure-C math helpers shared by the control modules and sensor drivers.
 * No HAL/RTOS dependencies, so host tests compile against this directly. */

#define GRAVITY 9.796f /* local g used by the Mahony-tuned filter, m/s^2 */
#define RAD2DEG 57.2957795f
#define DEG2RAD 0.0174532925f
#define PI_F    3.14159265358979f

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* Euclidean length of a 3-vector. */
static inline float vec3_norm(const float v[3]) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

static inline float vec3_dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static inline void vec3_cross(const float a[3], const float b[3], float out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static inline bool vec3_finite(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}
