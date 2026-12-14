#include "gust.h"

#include <math.h>

#include "sim_math.h"
#include "sim_rng.h"

#define FT_M           0.3048
#define LOW_ALT_TOP_FT 1000.0 /* MIL-F-8785C low-altitude model up to here */
#define HIGH_ALT_FT    2000.0 /* medium/high-altitude model from here, 1750 ft scales */
#define HIGH_ALT_L_FT  1750.0
#define MIN_HEIGHT_FT  10.0
#define MIN_AIRSPEED   1.0 /* m/s; frozen turbulence stops evolving at zero airspeed */

static void low_altitude_scales_ft(double h_ft, double *l_uv, double *l_w)
{
    *l_uv = h_ft / pow(0.177 + 0.000823 * h_ft, 1.2);
    *l_w  = h_ft;
}

void gust_length_scales(double height_m, double *l_uv, double *l_w)
{
    const double h_ft = fmax(height_m / FT_M, MIN_HEIGHT_FT);
    double uv_ft, w_ft;
    if (h_ft <= LOW_ALT_TOP_FT) {
        low_altitude_scales_ft(h_ft, &uv_ft, &w_ft);
    } else if (h_ft >= HIGH_ALT_FT) {
        uv_ft = w_ft = HIGH_ALT_L_FT;
    } else {
        double uv0, w0;
        low_altitude_scales_ft(LOW_ALT_TOP_FT, &uv0, &w0);
        const double f = (h_ft - LOW_ALT_TOP_FT) / (HIGH_ALT_FT - LOW_ALT_TOP_FT);
        uv_ft          = uv0 + f * (HIGH_ALT_L_FT - uv0);
        w_ft           = w0 + f * (HIGH_ALT_L_FT - w0);
    }
    *l_uv = uv_ft * FT_M;
    *l_w  = w_ft * FT_M;
}

void gust_velocity_w(const gust_t *g, double out[3])
{
    out[0] = g->comp[0] * g->along_w[0] - g->comp[1] * g->along_w[1];
    out[1] = g->comp[0] * g->along_w[1] + g->comp[1] * g->along_w[0];
    out[2] = g->comp[2];
}

void gust_init(gust_t *g, double sigma_mps, double wind_from_deg, uint32_t seed)
{
    const double from = wind_from_deg * SIM_DEG2RAD;
    *g                = (gust_t){.sigma_mps = sigma_mps, .along_w = {-cos(from), -sin(from)}};
    g->rng            = sim_rng_seed(seed);
    for (int i = 0; i < 3; i++) g->comp[i] = sigma_mps * sim_rng_gauss(&g->rng);
}

void gust_step(gust_t *g, double dt_s, double height_m, double airspeed_mps)
{
    double l_uv, l_w;
    gust_length_scales(height_m, &l_uv, &l_w);
    const double v    = fmax(airspeed_mps, MIN_AIRSPEED);
    const double l[3] = {l_uv, l_uv, l_w};
    for (int i = 0; i < 3; i++) {
        /* Exact discretisation of the first-order Dryden filter: the stationary variance stays sigma^2. */
        const double a = exp(-v * dt_s / l[i]);
        g->comp[i]     = a * g->comp[i] + g->sigma_mps * sqrt(1.0 - a * a) * sim_rng_gauss(&g->rng);
    }
}
