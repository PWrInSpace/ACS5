#include "control/qbar.h"

#include "utils/mathx.h"

#include <math.h>

#define KELVIN_OFFSET     273.15f
#define R_DRY_AIR_J_KG_K  287.05f

float qbar_from_baro(bool baro_valid, float pressure_pa, float temperature_c,
                     const float vel_mps[3])
{
    if (!baro_valid || !isfinite(pressure_pa) || !isfinite(temperature_c))
        return 0.0f;

    const float rho = pressure_pa / (R_DRY_AIR_J_KG_K * (temperature_c + KELVIN_OFFSET));
    const float vsq = vec3_dot(vel_mps, vel_mps);
    if (!isfinite(rho) || !isfinite(vsq) || !(rho > 0.0f))
        return 0.0f;
    return 0.5f * rho * vsq;
}
