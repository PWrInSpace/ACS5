/* X-layout canard mixer; delta_i > 0 is a positive roll moment (docs/aero_format.md). */
#pragma once

#include "config/airframe.h"

/* delta_i = u_z - (u_x cos phi_i + u_y sin phi_i), u about body +X/+Y/+Z, phi_i = roll_pos_rad[i] from +X toward +Y.
 * All four scaled by one factor to max|delta_i| <= max_deflection_rad (> 0); returns it (1 = unsaturated). */
float mixer_x(const float u[3], const float roll_pos_rad[CANARD_COUNT], float max_deflection_rad,
              float delta_out[CANARD_COUNT]);
