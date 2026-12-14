/* Dynamic pressure for the attitude controller's gain scheduling. */
#pragma once

#include <stdbool.h>

/* Air state of the last valid baro sample, the start of the ISA extrapolation without one. */
typedef struct
{
    float pressure_pa, temp_k, alt_m;
    bool set;
} qbar_anchor_t;

/* 0.5 * rho * |v|^2. With baro_valid, rho from pressure and temperature (dry air) and the anchor moves to
   this sample at alt_m; otherwise rho from the anchor carried to alt_m along the ISA troposphere lapse.
   0 when unknown. */
float qbar_update(qbar_anchor_t *a, bool baro_valid, float pressure_pa, float temperature_c, float alt_m,
                  const float vel_mps[3]);
