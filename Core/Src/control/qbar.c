#include "control/qbar.h"

#include "utils/mathx.h"

#include <math.h>

#define KELVIN_OFFSET    273.15f
#define R_DRY_AIR_J_KG_K 287.05f
#define ISA_LAPSE_K_M    (-0.0065f) /* ISO 2533 troposphere */
#define G0_MS2           9.80665f

/* Density at alt_m from the anchor, hydrostatic along the ISA lapse; NAN when unknown. */
static float isa_density(const qbar_anchor_t *a, float alt_m)
{
    if (!a->set || !isfinite(alt_m)) return NAN;
    const float t = a->temp_k + ISA_LAPSE_K_M * (alt_m - a->alt_m);
    if (!(t > 0.0f)) return NAN;
    const float p = a->pressure_pa * powf(t / a->temp_k, -G0_MS2 / (ISA_LAPSE_K_M * R_DRY_AIR_J_KG_K));
    return p / (R_DRY_AIR_J_KG_K * t);
}

float qbar_update(qbar_anchor_t *a, bool baro_valid, float pressure_pa, float temperature_c, float alt_m,
                  const float vel_mps[3])
{
    const float temp_k = temperature_c + KELVIN_OFFSET;
    float rho;
    if (baro_valid && isfinite(pressure_pa) && pressure_pa > 0.0f && isfinite(temp_k) && temp_k > 0.0f) {
        rho = pressure_pa / (R_DRY_AIR_J_KG_K * temp_k);
        if (isfinite(alt_m))
            *a = (qbar_anchor_t){.pressure_pa = pressure_pa, .temp_k = temp_k, .alt_m = alt_m, .set = true};
    } else {
        rho = isa_density(a, alt_m);
    }
    const float vsq = vec3_dot(vel_mps, vel_mps);
    if (!isfinite(rho) || !isfinite(vsq) || !(rho > 0.0f)) return 0.0f;
    return 0.5f * rho * vsq;
}
