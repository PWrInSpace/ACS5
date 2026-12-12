/* ISA atmosphere (ISO 2533) for the host simulator. */
#pragma once

#include <stdbool.h>

#define ATMOS_G0_MS2 9.80665 /* standard gravity */

typedef struct
{
    double t_k, p_pa, rho_kgm3, a_mps;
} atmos_t;

/* ISA state at geopotential altitude [m]: ISO 2533 troposphere, -2 km..11 km; false outside. */
bool atmos_isa(double altitude_m, atmos_t *out);
