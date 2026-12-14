/* Deterministic random numbers for the simulator models: xorshift32 and Box-Muller. */
#pragma once
#include <math.h>
#include <stdint.h>

#include "sim_math.h"

/* Generator state from a seed: never 0, the fixed point of xorshift32. */
static inline uint32_t sim_rng_seed(uint32_t seed)
{
    /* MurmurHash3 fmix32: the first xorshift32 outputs of a small seed are small too. */
    uint32_t x = seed;
    x ^= x >> 16;
    x *= 0x85EBCA6Bu;
    x ^= x >> 13;
    x *= 0xC2B2AE35u;
    x ^= x >> 16;
    return x != 0u ? x : 0x9E3779B9u;
}

static inline uint32_t sim_rng_next(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/* Uniform deviate in (lo, hi); never lo itself, since xorshift32 does not output 0. */
static inline double sim_rng_uniform(uint32_t *state, double lo, double hi)
{
    return lo + (hi - lo) * (sim_rng_next(state) / 4294967296.0);
}

/* Standard normal deviate. */
static inline double sim_rng_gauss(uint32_t *state)
{
    const double u1 = sim_rng_uniform(state, 0.0, 1.0); /* > 0, so log(u1) is finite */
    const double u2 = sim_rng_uniform(state, 0.0, 1.0);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * SIM_PI * u2);
}
