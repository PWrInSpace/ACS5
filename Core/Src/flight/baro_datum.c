#include "flight/baro_datum.h"

#include "sensor_drivers/baro/ms5611_math.h"

#define BARO_DATUM_STANDARD_PA 101325.0f

baro_datum_t baro_datum_init(void)
{
    return (baro_datum_t){ .pad_pa = BARO_DATUM_STANDARD_PA, .set = false };
}

bool baro_datum_update(baro_datum_t *d, float pressure_pa, bool on_pad, float *alt_m)
{
    *alt_m = ms5611_pressure_to_altitude(pressure_pa, d->pad_pa);

    /* The first pad sample is measured against the standard atmosphere, not the pad. */
    const bool above_pad = d->set || !on_pad;
    if (on_pad)
    {
        d->pad_pa = pressure_pa;
        d->set    = true;
    }
    return above_pad;
}
