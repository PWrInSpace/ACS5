/* Dynamic pressure from barometric density, and from the ISA carried from the last baro sample. */
#include <math.h>

#include "test_assert.h"

#include "control/qbar.h"

static const float V100[3] = {0.0f, 0.0f, 100.0f};

/* qbar of one valid sample with a fresh anchor. */
static float from_baro(float pressure_pa, float temperature_c, const float v[3])
{
    qbar_anchor_t a = {0};
    return qbar_update(&a, true, pressure_pa, temperature_c, 0.0f, v);
}

static void test_sea_level_isa(void)
{
    /* ISA sea level: rho = 1.2250 kg/m^3 -> q = 6125 Pa at 100 m/s. */
    CHECK_NEAR(from_baro(101325.0f, 15.0f, V100), 6125.0f, 2.0f);
}

static void test_uses_full_velocity_vector(void)
{
    const float v[3]  = {30.0f, 40.0f, 0.0f};
    const float vz[3] = {0.0f, 0.0f, 50.0f};
    CHECK_NEAR(from_baro(90000.0f, 5.0f, v), from_baro(90000.0f, 5.0f, vz), 1e-3f);
}

static void test_unknown_inputs_give_zero(void)
{
    const float v_nan[3] = {0.0f, 0.0f, NAN};
    qbar_anchor_t a      = {0};
    CHECK(qbar_update(&a, false, 101325.0f, 15.0f, 0.0f, V100) == 0.0f);
    CHECK(from_baro(NAN, 15.0f, V100) == 0.0f);
    CHECK(from_baro(101325.0f, INFINITY, V100) == 0.0f);
    CHECK(from_baro(101325.0f, 15.0f, v_nan) == 0.0f);
    CHECK(from_baro(-5.0f, 15.0f, V100) == 0.0f);
    CHECK(!a.set);
}

static void test_fallback_is_continuous_at_the_anchor(void)
{
    qbar_anchor_t a    = {0};
    const float q_baro = qbar_update(&a, true, 95000.0f, 10.0f, 120.0f, V100);
    CHECK(a.set);
    CHECK_NEAR(qbar_update(&a, false, NAN, NAN, 120.0f, V100), q_baro, 1e-4f * q_baro);
}

static void test_fallback_follows_isa_with_altitude(void)
{
    qbar_anchor_t a = {0};
    (void)qbar_update(&a, true, 101325.0f, 15.0f, 0.0f, V100);
    /* ISA at 1500 m: rho = 1.0581 kg/m^3. */
    CHECK_NEAR(qbar_update(&a, false, 0.0f, 0.0f, 1500.0f, V100), 0.5f * 1.0581f * 1e4f, 0.01f * 5290.0f);
}

static void test_invalid_sample_keeps_the_anchor(void)
{
    qbar_anchor_t a = {0};
    (void)qbar_update(&a, true, 101325.0f, 15.0f, 0.0f, V100);
    (void)qbar_update(&a, false, 50000.0f, -40.0f, 300.0f, V100);
    CHECK(a.pressure_pa == 101325.0f && a.alt_m == 0.0f);
}

static void test_fallback_without_altitude_is_unknown(void)
{
    qbar_anchor_t a = {0};
    (void)qbar_update(&a, true, 101325.0f, 15.0f, NAN, V100);
    CHECK(!a.set);
    (void)qbar_update(&a, true, 101325.0f, 15.0f, 0.0f, V100);
    CHECK(qbar_update(&a, false, 0.0f, 0.0f, NAN, V100) == 0.0f);
}

int main(void)
{
    test_sea_level_isa();
    test_uses_full_velocity_vector();
    test_unknown_inputs_give_zero();
    test_fallback_is_continuous_at_the_anchor();
    test_fallback_follows_isa_with_altitude();
    test_invalid_sample_keeps_the_anchor();
    test_fallback_without_altitude_is_unknown();
    return test_report("qbar");
}
