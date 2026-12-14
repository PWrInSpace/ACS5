/* Quaternion constructors and measurements for host tests. */
#pragma once

#include <math.h>

#include "utils/mathx.h"
#include "utils/quat.h"

/* Rotation by angle [rad] about the unit axis (x, y, z). */
static inline quat_t axis_angle(float x, float y, float z, float angle)
{
    float s = sinf(angle * 0.5f);
    return (quat_t){cosf(angle * 0.5f), x * s, y * s, z * s};
}

/* Wrap an angle to (-pi, pi]. */
static inline float quat_wrap_pi(float a)
{
    if (fabsf(a) > 2.0f * PI_F) a = fmodf(a, 2.0f * PI_F);
    if (a > PI_F) a -= 2.0f * PI_F;
    if (a <= -PI_F) a += 2.0f * PI_F;
    return a;
}

/* Signed twist of q about a unit axis (swing-twist, either order), wrapped to (-pi, pi];
 * a degenerate q reports 0. */
static inline float quat_twist_angle(quat_t q, const float axis[3])
{
    float d = q.x * axis[0] + q.y * axis[1] + q.z * axis[2];
    float n = sqrtf(q.w * q.w + d * d);
    if (n < 1e-9f) return 0.0f;
    return quat_wrap_pi(2.0f * atan2f(d, q.w));
}
