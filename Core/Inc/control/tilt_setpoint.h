/* Tilt setpoint for the pitch-over maneuver.
 * Tilt vector: world-horizontal (x, y), direction = where the nose leans,
 * magnitude = angle of body +Z from world up [rad]. */
#pragma once

#include <stdbool.h>

#include "control/trapezoid.h"
#include "utils/quat.h"

typedef struct
{
    float s[2];        /* current tilt setpoint */
    float from[2];     /* start of the current straight path */
    float dir[2];      /* unit direction of the path; {0,0} for a zero-length path */
    trapezoid_t path;  /* distance travelled along dir [rad] */
} tilt_sp_t;

/* Holds s at start, with no path pending. */
void tilt_sp_init(tilt_sp_t *t, const float start[2]);

/* Starts a straight, trapezoid-profiled path from the current s to target, from rest. */
void tilt_sp_goto(tilt_sp_t *t, const float target[2], float max_rate, float max_accel);

void tilt_sp_step(tilt_sp_t *t, float dt_s);
bool tilt_sp_done(const tilt_sp_t *t);

/* Tilt vector of a world-frame axis: |out| = atan2(hypot(x,y), z); {0,0} with no horizontal part. */
void tilt_vec_from_axis(const float axis_w[3], float out[2]);

/* Unit world-frame axis of tilt vector s. */
void tilt_axis_from_vec(const float s[2], float axis_w[3]);

/* World-horizontal unit direction of body azimuth az (from +X_b toward +Y_b) at attitude q;
 * {0,0} if undefined. */
void maneuver_dir_w(quat_t q, float body_az_rad, float out[2]);
