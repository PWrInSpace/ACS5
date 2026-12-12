/* Quaternion constructors for host tests. */
#pragma once

#include <math.h>

#include "utils/quat.h"

/* Rotation by angle [rad] about the unit axis (x, y, z). */
static inline quat_t axis_angle(float x, float y, float z, float angle)
{
    float s = sinf(angle * 0.5f);
    return (quat_t){cosf(angle * 0.5f), x * s, y * s, z * s};
}
