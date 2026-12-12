#include "control/mixer_x.h"

#include <math.h>

float mixer_x(const float u[3], const float roll_pos_rad[CANARD_COUNT], float max_deflection_rad,
              float delta_out[CANARD_COUNT])
{
    float peak = 0.0f;
    for (int i = 0; i < CANARD_COUNT; i++) {
        /* Canards sit ahead of the CG: delta_i > 0 gives a pitch/yaw moment along -r_i. */
        delta_out[i] = u[2] - (u[0] * cosf(roll_pos_rad[i]) + u[1] * sinf(roll_pos_rad[i]));
        peak         = fmaxf(peak, fabsf(delta_out[i]));
    }
    if (peak <= max_deflection_rad) return 1.0f;

    /* One factor for all four keeps the moment direction; clipping each canard alone would not. */
    const float scale = max_deflection_rad / peak;
    for (int i = 0; i < CANARD_COUNT; i++) delta_out[i] *= scale;
    return scale;
}
