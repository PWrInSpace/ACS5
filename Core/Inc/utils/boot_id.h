/* Random 32-bit identifier of this boot, to tell its log records from older ones on the card. */
#pragma once

#include <stdint.h>

/* Nonzero; from the hardware RNG, or from the cycle counter and device ID if the RNG fails. */
uint32_t boot_id_generate(void);
