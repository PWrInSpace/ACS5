/* Pad datum tracking: the first pad sample is withheld, later ones are measured
 * against the previous pad sample, flight freezes the datum. */
#include "test_assert.h"

#include "flight/baro_datum.h"
#include "sensor_drivers/baro/ms5611_math.h"

#define PAD_PA 95000.0f

static void test_first_pad_sample_is_withheld(void)
{
    baro_datum_t d = baro_datum_init();
    float alt      = 0.0f;
    CHECK(!baro_datum_update(&d, PAD_PA, true, &alt));
    CHECK(d.set);
    CHECK_NEAR(d.pad_pa, PAD_PA, 1e-3f);
}

static void test_later_pad_samples_publish_and_track(void)
{
    baro_datum_t d = baro_datum_init();
    float alt      = 0.0f;
    (void)baro_datum_update(&d, PAD_PA, true, &alt);
    CHECK(baro_datum_update(&d, PAD_PA, true, &alt));
    CHECK_NEAR(alt, 0.0f, 1e-3f);
    CHECK(baro_datum_update(&d, PAD_PA - 12.0f, true, &alt));
    CHECK(alt > 0.5f && alt < 1.5f);
    CHECK_NEAR(d.pad_pa, PAD_PA - 12.0f, 1e-3f);
}

static void test_flight_freezes_datum(void)
{
    baro_datum_t d = baro_datum_init();
    float alt      = 0.0f;
    (void)baro_datum_update(&d, PAD_PA, true, &alt);
    const float p = PAD_PA - 1500.0f;
    CHECK(baro_datum_update(&d, p, false, &alt));
    CHECK_NEAR(alt, ms5611_pressure_to_altitude(p, PAD_PA), 1e-3f);
    CHECK(baro_datum_update(&d, p, false, &alt));
    CHECK_NEAR(d.pad_pa, PAD_PA, 1e-3f);
}

static void test_no_pad_sample_uses_standard_atmosphere(void)
{
    baro_datum_t d = baro_datum_init();
    float alt      = 0.0f;
    CHECK(baro_datum_update(&d, PAD_PA, false, &alt));
    CHECK_NEAR(alt, ms5611_pressure_to_altitude(PAD_PA, 101325.0f), 1e-3f);
    CHECK(!d.set);
}

int main(void)
{
    test_first_pad_sample_is_withheld();
    test_later_pad_samples_publish_and_track();
    test_flight_freezes_datum();
    test_no_pad_sample_uses_standard_atmosphere();
    return test_report("baro_datum");
}
