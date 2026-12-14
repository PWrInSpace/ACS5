/* Pad health and buzzer patterns: error code N as N short beeps repeating, the safe-mode code, the
 * ready tone and chirp. HAL-free. */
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
/* Safe mode: one long and one short tone per code period, unlike any unit code. */
#define BUZZER_SAFE_LONG_MS 600u
/* Ready chirp: short, in the silent tail of every third code period, so it never meets a code beep. */
#define BUZZER_READY_CHIRP_PERIOD_MS (3u * BUZZER_CODE_PERIOD_MS)
#define BUZZER_READY_CHIRP_AT_MS     2500u
#define BUZZER_READY_CHIRP_MS        60u

typedef struct
{
    bool imu, baro, sd, mag;
} pad_health_t;

/* The first failing unit, most critical first. */
pad_code_t pad_error_code(const pad_health_t *h);

/* Every unit the flight needs is up; the magnetometer is not one of them. */
bool pad_go(const pad_health_t *h);

/* First condition keeping the vehicle from ready ("calib", "datum", "imu", "baro", "sd"); NULL if none. */
const char *pad_not_ready_reason(bool calib_done, bool datum_set, const pad_health_t *h);

typedef struct
{
    bool safe_mode;          /* booted from a fault: control off for this run */
    pad_code_t code;         /* pad_error_code */
    bool ready;              /* calibrated, datum set, pad_go */
    uint32_t ms_since_ready; /* since ready last became true */
} pad_tone_input_t;

/* Whether the buzzer is on at t_ms: the safe-mode code over everything, then the ready tone, then
 * the error code, with the ready chirp while ready. */
bool pad_tone_on(const pad_tone_input_t *in, uint32_t t_ms);

/* Whether the tone is on at t_ms for error code `code` (0 = silent). */
bool buzzer_code_tone_on(uint8_t code, uint32_t t_ms);

/* Whether the ready tone is on ms_since_ready after the vehicle became ready. */
bool buzzer_ready_tone_on(uint32_t ms_since_ready);
