/* Pad buzzer patterns: error code N as N short beeps repeating, and the ready tone. HAL-free. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define BUZZER_CODE_PERIOD_MS 3000u /* one code, then silence until the next */
#define BUZZER_CODE_BEEP_MS   150u
#define BUZZER_CODE_SLOT_MS   400u /* beep plus the gap after it */

/* Pad error codes, most critical first: the code of the first failing unit is beeped. */
typedef enum
{
    PAD_CODE_NONE = 0,
    PAD_CODE_IMU  = 1,
    PAD_CODE_BARO = 2,
    PAD_CODE_SD   = 3,
    PAD_CODE_MAG  = 4,
} pad_code_t;

#define BUZZER_CODE_MAX PAD_CODE_MAG
#define BUZZER_READY_MS 1000u /* one long tone, unlike any code's short beeps */

/* Whether the tone is on at t_ms for error code `code` (0 = silent). */
bool buzzer_code_tone_on(uint8_t code, uint32_t t_ms);

/* Whether the ready tone is on ms_since_ready after the vehicle became ready. */
bool buzzer_ready_tone_on(uint32_t ms_since_ready);
