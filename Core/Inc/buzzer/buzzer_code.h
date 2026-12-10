/* Pad error code pattern: N short beeps, then silence, repeating. HAL-free. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define BUZZER_CODE_PERIOD_MS 3000u   /* one code, then silence until the next */
#define BUZZER_CODE_BEEP_MS   150u
#define BUZZER_CODE_SLOT_MS   400u    /* beep plus the gap after it */

/* Whether the tone is on at t_ms for error code `code` (0 = silent). */
bool buzzer_code_tone_on(uint8_t code, uint32_t t_ms);
