/* Pad buzzer patterns: N beeps per period for code N, and the ready tone. */
#include "test_assert.h"

#include "buzzer/buzzer_code.h"

_Static_assert(BUZZER_READY_MS > BUZZER_CODE_BEEP_MS, "the ready tone is longer than a code beep");

/* Rising edges of the tone over one period, sampled every millisecond. */
static unsigned beeps_in_period(uint8_t code, uint32_t start_ms)
{
    unsigned n = 0;
    bool prev  = false;
    for (uint32_t t = start_ms; t < start_ms + BUZZER_CODE_PERIOD_MS; t++) {
        bool on = buzzer_code_tone_on(code, t);
        if (on && !prev) n++;
        prev = on;
    }
    return n;
}

static void test_code_n_gives_n_beeps(void)
{
    for (uint8_t code = 0; code <= BUZZER_CODE_MAX; code++) {
        CHECK(beeps_in_period(code, 0) == code);
        CHECK(beeps_in_period(code, 5u * BUZZER_CODE_PERIOD_MS) == code);
    }
}

static void test_beep_timing(void)
{
    CHECK(buzzer_code_tone_on(2, 0));
    CHECK(buzzer_code_tone_on(2, BUZZER_CODE_BEEP_MS - 1u));
    CHECK(!buzzer_code_tone_on(2, BUZZER_CODE_BEEP_MS));
    CHECK(buzzer_code_tone_on(2, BUZZER_CODE_SLOT_MS));
    CHECK(!buzzer_code_tone_on(2, 2u * BUZZER_CODE_SLOT_MS));
    CHECK(!buzzer_code_tone_on(2, BUZZER_CODE_PERIOD_MS - 1u));
}

static void test_ready_tone_is_one_long_tone(void)
{
    CHECK(buzzer_ready_tone_on(0));
    CHECK(buzzer_ready_tone_on(BUZZER_READY_MS - 1u));
    CHECK(!buzzer_ready_tone_on(BUZZER_READY_MS));
}

static pad_health_t all_up(void)
{
    return (pad_health_t){.imu = true, .baro = true, .sd = true, .mag = true};
}

static void test_first_failing_unit_is_coded(void)
{
    pad_health_t h = all_up();
    CHECK(pad_error_code(&h) == PAD_CODE_NONE);
    h.mag = false;
    CHECK(pad_error_code(&h) == PAD_CODE_MAG);
    h.sd = false;
    CHECK(pad_error_code(&h) == PAD_CODE_SD);
    h.baro = false;
    CHECK(pad_error_code(&h) == PAD_CODE_BARO);
    h.imu = false;
    CHECK(pad_error_code(&h) == PAD_CODE_IMU);
}

/* The magnetometer is the only unit the vehicle may fly without. */
static void test_only_the_magnetometer_is_go(void)
{
    pad_health_t h = all_up();
    CHECK(pad_go(&h));
    h.mag = false;
    CHECK(pad_go(&h));
    h     = all_up();
    h.imu = false;
    CHECK(!pad_go(&h));
    h      = all_up();
    h.baro = false;
    CHECK(!pad_go(&h));
    h    = all_up();
    h.sd = false;
    CHECK(!pad_go(&h));
}

/* Rising edges of pad_tone_on over [start, start + len) ms. */
static unsigned tone_edges(const pad_tone_input_t *in, uint32_t start, uint32_t len)
{
    unsigned n = 0;
    bool prev  = false;
    for (uint32_t t = start; t < start + len; t++) {
        const bool on = pad_tone_on(in, t);
        if (on && !prev) n++;
        prev = on;
    }
    return n;
}

/* Safe mode: a long and a short tone every period, whatever else is failing. */
static void test_safe_mode_has_its_own_code(void)
{
    const pad_tone_input_t in = {.safe_mode = true, .code = PAD_CODE_BARO};
    CHECK(tone_edges(&in, 0, BUZZER_CODE_PERIOD_MS) == 2);
    CHECK(pad_tone_on(&in, BUZZER_SAFE_LONG_MS - 1u));
    CHECK(!pad_tone_on(&in, BUZZER_SAFE_LONG_MS));
    CHECK(tone_edges(&in, 7u * BUZZER_CODE_PERIOD_MS, BUZZER_CODE_PERIOD_MS) == 2);
}

/* Ready: the long tone once, then a short chirp every chirp period, outside any code beep. */
static void test_ready_tone_then_chirps(void)
{
    pad_tone_input_t in = {.ready = true, .ms_since_ready = 0};
    CHECK(pad_tone_on(&in, 123u));
    in.ms_since_ready = BUZZER_READY_MS;
    CHECK(tone_edges(&in, 0, BUZZER_READY_CHIRP_PERIOD_MS) == 1);
    CHECK(tone_edges(&in, 4u * BUZZER_READY_CHIRP_PERIOD_MS, BUZZER_READY_CHIRP_PERIOD_MS) == 1);

    /* ready with the magnetometer down: code 4 and the chirp, never overlapping */
    in.code = PAD_CODE_MAG;
    CHECK(tone_edges(&in, 0, BUZZER_READY_CHIRP_PERIOD_MS) ==
          PAD_CODE_MAG * (BUZZER_READY_CHIRP_PERIOD_MS / BUZZER_CODE_PERIOD_MS) + 1u);

    /* not ready: no chirp */
    in.ready = false;
    in.code  = PAD_CODE_NONE;
    CHECK(tone_edges(&in, 0, BUZZER_READY_CHIRP_PERIOD_MS) == 0);
}

#include <string.h>

static void test_not_ready_names_the_first_missing_condition(void)
{
    pad_health_t h = all_up();
    CHECK(pad_not_ready_reason(true, true, &h) == NULL);
    h.mag = false;
    CHECK(pad_not_ready_reason(true, true, &h) == NULL);
    h.sd = false;
    CHECK(strcmp(pad_not_ready_reason(true, true, &h), "sd") == 0);
    h.baro = false;
    CHECK(strcmp(pad_not_ready_reason(true, true, &h), "baro") == 0);
    CHECK(strcmp(pad_not_ready_reason(true, false, &h), "datum") == 0);
    CHECK(strcmp(pad_not_ready_reason(false, false, &h), "calib") == 0);
}

int main(void)
{
    test_code_n_gives_n_beeps();
    test_beep_timing();
    test_ready_tone_is_one_long_tone();
    test_first_failing_unit_is_coded();
    test_only_the_magnetometer_is_go();
    test_safe_mode_has_its_own_code();
    test_ready_tone_then_chirps();
    test_not_ready_names_the_first_missing_condition();
    return test_report("buzzer_code");
}
