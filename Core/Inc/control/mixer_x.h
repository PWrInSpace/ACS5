/* X-layout canard mixer; delta_i > 0 is a positive roll moment (docs/aero_format.md). */
#pragma once

/* delta_i = u_z - (u_x cos phi_i + u_y sin phi_i), phi_i = roll_pos_rad[i] from body +X toward +Y;
 * all four scaled by one factor when max|delta_i| > max_deflection_rad (> 0).
 * u: deflection-unit commands about body +X, +Y, +Z. Returns the uniform scale applied (1 = unsaturated). */
float mixer_x(const float u[3], const float roll_pos_rad[4], float max_deflection_rad, float delta_out[4]);
