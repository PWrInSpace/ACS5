/* Wind gusts: Dryden longitudinal spectrum on three world axes, MIL-F-8785C length scales. */
#pragma once
#include <stdint.h>

#define FT_M 0.3048 /* metres per foot */

typedef struct
{
    double sigma_mps;  /* RMS of each component */
    double along_w[2]; /* horizontal unit vector the mean wind blows toward */
    double comp[3];    /* along the mean wind, across it (to its left), up; m/s */
    uint32_t rng;
} gust_t;

/* Gust of RMS sigma_mps per axis, along and across the mean wind from wind_from_deg and vertical; the
   initial state is a draw from the stationary distribution. */
void gust_init(gust_t *g, double sigma_mps, double wind_from_deg, uint32_t seed);

/* Advances the gust by dt_s at height_m above ground and airspeed_mps. */
void gust_step(gust_t *g, double dt_s, double height_m, double airspeed_mps);

/* Current gust velocity in world axes. */
void gust_velocity_w(const gust_t *g, double out[3]);

/* Length scales along/across the mean wind (*l_uv) and vertical (*l_w) at height_m, m. */
void gust_length_scales(double height_m, double *l_uv, double *l_w);
