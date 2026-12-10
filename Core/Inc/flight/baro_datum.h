/* Pad pressure datum: barometric altitude in metres above the launch site. */
#pragma once

#include <stdbool.h>

typedef struct
{
    float pad_pa;   /* reference pressure; standard atmosphere until set */
    bool  set;      /* a pad sample has been taken as the datum */
} baro_datum_t;

/* Datum at the standard atmosphere, not yet set. */
baro_datum_t baro_datum_init(void);

/* Altitude of pressure_pa above the datum into *alt_m, then on the pad (STANDBY)
 * take pressure_pa as the new datum; false when *alt_m is not above a pad datum. */
bool baro_datum_update(baro_datum_t *d, float pressure_pa, bool on_pad, float *alt_m);
