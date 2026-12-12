#include "atmos.h"

#include <math.h>

#define T0_K           288.15
#define P0_PA          101325.0
#define LAPSE_K_PER_M  0.0065
#define R_AIR_JKGK     287.05287
#define GAMMA_AIR      1.4
#define MIN_ALTITUDE_M (-2000.0)
#define TROPOPAUSE_M   11000.0

bool atmos_isa(double altitude_m, atmos_t *out)
{
    if (!(altitude_m >= MIN_ALTITUDE_M && altitude_m <= TROPOPAUSE_M)) return false;
    const double t = T0_K - LAPSE_K_PER_M * altitude_m;
    const double p = P0_PA * pow(t / T0_K, ATMOS_G0_MS2 / (R_AIR_JKGK * LAPSE_K_PER_M));
    out->t_k       = t;
    out->p_pa      = p;
    out->rho_kgm3  = p / (R_AIR_JKGK * t);
    out->a_mps     = sqrt(GAMMA_AIR * R_AIR_JKGK * t);
    return true;
}
