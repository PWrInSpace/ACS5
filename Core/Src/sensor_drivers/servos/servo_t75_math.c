#include "sensor_drivers/servos/servo_t75_math.h"
#include "config/airframe.h"
#include "utils/mathx.h"

#include <math.h>
#include <stdlib.h>

servo_t75_config_t servo_t75_config_rocket_default(void)
{
    servo_t75_config_t cfg = {
        .neutral_us     = {1500, 1500, 1500, 1500},  // per-servo neutral
        .min_us         = {1300, 1300, 1300, 1300},  // neutral - 200
        .max_us         = {1700, 1700, 1720, 1720},  // neutral + 200 (+220 on fins 2-3)
        .direction_sign = AIRFRAME_CANARD_SERVO_SIGN,
        .us_per_deg     = SERVO_T75_US_PER_DEG,
        .max_angle_deg  = AIRFRAME_MAX_DEFLECTION_DEG,
        .slew_us_per_ms = AIRFRAME_CANARD_SLEW_DEGS * SERVO_T75_US_PER_DEG / 1000.0f,
    };
    return cfg;
}

servo_t75_limits_t servo_t75_limits(const servo_t75_config_t *cfg, int i)
{
    return (servo_t75_limits_t){
        .neutral_us     = cfg->neutral_us[i],
        .min_us         = cfg->min_us[i],
        .max_us         = cfg->max_us[i],
        .direction_sign = cfg->direction_sign[i],
        .us_per_deg     = cfg->us_per_deg,
    };
}

float servo_t75_pulse_to_deg(uint16_t pulse_us, const servo_t75_limits_t *lim)
{
    const float sign = (lim->direction_sign >= 0) ? 1.0f : -1.0f;
    return sign * ((float)pulse_us - (float)lim->neutral_us) / lim->us_per_deg;
}

uint16_t servo_t75_angle_to_pulse_us(float deg, const servo_t75_limits_t *lim, float max_angle_deg)
{
    max_angle_deg = fabsf(max_angle_deg);
    deg = clampf(deg, -max_angle_deg, max_angle_deg);

    const float sign      = (lim->direction_sign >= 0) ? 1.0f : -1.0f;
    const float offset_us = sign * deg * lim->us_per_deg;

    /* Round before clamping so the hard microsecond limits always win. */
    const float pulse = roundf((float)lim->neutral_us + offset_us);

    return (uint16_t)clampf(pulse, (float)lim->min_us, (float)lim->max_us);
}

uint16_t servo_t75_slew_step(uint16_t current, uint16_t target, float us_per_ms, uint32_t dt_ms)
{
    if (current == target || dt_ms == 0 || us_per_ms <= 0.0f)
        return current;

    const float max_delta = us_per_ms * (float)dt_ms;
    const int   diff      = (int)target - (int)current;

    if ((float)abs(diff) <= max_delta)
        return target;

    const float step        = (diff > 0) ? max_delta : -max_delta;
    const float new_pulse    = (float)current + step;
    const int   new_pulse_i  = (int)roundf(new_pulse);

    if (new_pulse_i < 0)
        return 0;
    if (new_pulse_i > 0xFFFF)
        return 0xFFFF;
    return (uint16_t)new_pulse_i;
}
