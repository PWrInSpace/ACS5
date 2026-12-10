// Pad error code pattern: N beeps per period, silence otherwise.
#include "test_assert.h"

#include "buzzer/buzzer_code.h"

/* Rising edges of the tone over one period, sampled every millisecond. */
static unsigned beeps_in_period(uint8_t code, uint32_t start_ms)
{
    unsigned n = 0;
    bool prev = false;
    for (uint32_t t = start_ms; t < start_ms + BUZZER_CODE_PERIOD_MS; t++) {
        bool on = buzzer_code_tone_on(code, t);
        if (on && !prev)
            n++;
        prev = on;
    }
    return n;
}

static void test_code_n_gives_n_beeps(void)
{
    for (uint8_t code = 0; code <= 3; code++) {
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

static void test_code_fits_in_period(void)
{
    CHECK(3u * BUZZER_CODE_SLOT_MS < BUZZER_CODE_PERIOD_MS);
}

int main(void)
{
    test_code_n_gives_n_beeps();
    test_beep_timing();
    test_code_fits_in_period();
    return test_report("buzzer_code");
}
