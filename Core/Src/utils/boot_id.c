#include "utils/boot_id.h"

#include "main.h"
#include "utils/timestamp.h"

/* A 32-bit word takes a few dozen RNG kernel clocks; this bounds the wait far above that. */
#define RNG_READY_SPINS 100000u

/* RNG kernel clock is HSI48 (RNGSEL reset value), already on for USB. */
static bool rng_read(uint32_t *out)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN;
    (void)RCC->AHB2ENR;
    RNG->CR |= RNG_CR_RNGEN;
    for (uint32_t i = 0; i < RNG_READY_SPINS; i++)
    {
        const uint32_t sr = RNG->SR;
        if (sr & (RNG_SR_SECS | RNG_SR_CECS))
            return false;
        if (sr & RNG_SR_DRDY)
        {
            *out = RNG->DR;
            return true;
        }
    }
    return false;
}

uint32_t boot_id_generate(void)
{
    uint32_t id;
    if (!rng_read(&id))
    {
        const uint32_t *uid = (const uint32_t *)UID_BASE;
        id = timestamp_cycles() ^ uid[0] ^ uid[1] ^ uid[2];
    }
    return id != 0u ? id : 1u;
}
