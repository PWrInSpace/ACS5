#include "buzzer/buzzer_code.h"

bool buzzer_code_tone_on(uint8_t code, uint32_t t_ms)
{
    const uint32_t t = t_ms % BUZZER_CODE_PERIOD_MS;
    return t / BUZZER_CODE_SLOT_MS < code && t % BUZZER_CODE_SLOT_MS < BUZZER_CODE_BEEP_MS;
}

bool buzzer_ready_tone_on(uint32_t ms_since_ready)
{
    return ms_since_ready < BUZZER_READY_MS;
}
