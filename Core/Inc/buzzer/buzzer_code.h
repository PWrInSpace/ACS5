/* Pad buzzer patterns: error code N as N short beeps repeating, and the ready tone. HAL-free. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define BUZZER_CODE_PERIOD_MS 3000u   /* one code, then silence until the next */
#define BUZZER_CODE_BEEP_MS   150u
#define BUZZER_CODE_SLOT_MS   400u    /* beep plus the gap after it */

#define BUZZER_CODE_MAX       4u
#define BUZZER_READY_MS       1000u   /* one long tone, unlike any code's short beeps */

/* Whether the tone is on at t_ms for error code `code` (0 = silent). */
bool buzzer_code_tone_on(uint8_t code, uint32_t t_ms);

/* Whether the ready tone is on ms_since_ready after the vehicle became ready. */
bool buzzer_ready_tone_on(uint32_t ms_since_ready);
