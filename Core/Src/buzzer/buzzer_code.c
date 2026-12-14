#include "buzzer/buzzer_code.h"

#include <stddef.h>

bool buzzer_code_tone_on(uint8_t code, uint32_t t_ms)
{
    const uint32_t t = t_ms % BUZZER_CODE_PERIOD_MS;
    return t / BUZZER_CODE_SLOT_MS < code && t % BUZZER_CODE_SLOT_MS < BUZZER_CODE_BEEP_MS;
}

bool buzzer_ready_tone_on(uint32_t ms_since_ready) { return ms_since_ready < BUZZER_READY_MS; }

pad_code_t pad_error_code(const pad_health_t *h)
{
    if (!h->imu) return PAD_CODE_IMU;
    if (!h->baro) return PAD_CODE_BARO;
    if (!h->sd) return PAD_CODE_SD;
    if (!h->mag) return PAD_CODE_MAG;
    return PAD_CODE_NONE;
}

bool pad_go(const pad_health_t *h) { return h->imu && h->baro && h->sd; }

const char *pad_not_ready_reason(bool calib_done, bool datum_set, const pad_health_t *h)
{
    if (!calib_done) return "calib";
    if (!datum_set) return "datum";
    if (!h->imu) return "imu";
    if (!h->baro) return "baro";
    if (!h->sd) return "sd";
    return NULL;
}

static bool safe_tone_on(uint32_t t_ms)
{
    const uint32_t t = t_ms % BUZZER_CODE_PERIOD_MS;
    return t < BUZZER_SAFE_LONG_MS || (t >= BUZZER_SAFE_LONG_MS + BUZZER_CODE_SLOT_MS - BUZZER_CODE_BEEP_MS &&
                                       t < BUZZER_SAFE_LONG_MS + BUZZER_CODE_SLOT_MS);
}

static bool chirp_on(uint32_t t_ms)
{
    const uint32_t t = t_ms % BUZZER_READY_CHIRP_PERIOD_MS;
    return t >= BUZZER_READY_CHIRP_AT_MS && t < BUZZER_READY_CHIRP_AT_MS + BUZZER_READY_CHIRP_MS;
}

bool pad_tone_on(const pad_tone_input_t *in, uint32_t t_ms)
{
    if (in->safe_mode) return safe_tone_on(t_ms);
    if (in->ready && buzzer_ready_tone_on(in->ms_since_ready)) return true;
    return buzzer_code_tone_on((uint8_t)in->code, t_ms) || (in->ready && chirp_on(t_ms));
}
