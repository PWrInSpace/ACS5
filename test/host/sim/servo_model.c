#include "servo_model.h"

#include <math.h>

#include "sim_math.h"

void servo_model_init(servo_model_t *m, double tau_s)
{
    *m = (servo_model_t){.cfg = servo_t75_config_rocket_default(), .tau_s = tau_s};
    for (int i = 0; i < SERVO_T75_FIN_COUNT; i++)
        m->pulse_us[i] = m->cfg.neutral_us[i];
}

void servo_model_command(servo_model_t *m, const float cmd_rad[SERVO_T75_FIN_COUNT], uint32_t dt_ms)
{
    for (int i = 0; i < SERVO_T75_FIN_COUNT; i++) {
        const servo_t75_limits_t lim = servo_t75_limits(&m->cfg, i);
        const uint16_t target = servo_t75_angle_to_pulse_us((float)(cmd_rad[i] / SIM_DEG2RAD), &lim,
                                                            m->cfg.max_angle_deg);
        m->pulse_us[i] = servo_t75_slew_step(m->pulse_us[i], target, m->cfg.slew_us_per_ms, dt_ms);
    }
}

void servo_model_step(servo_model_t *m, double dt_s)
{
    const double k = 1.0 - exp(-dt_s / m->tau_s);
    for (int i = 0; i < SERVO_T75_FIN_COUNT; i++) {
        const servo_t75_limits_t lim = servo_t75_limits(&m->cfg, i);
        const double target = servo_t75_pulse_to_deg(m->pulse_us[i], &lim) * SIM_DEG2RAD;
        m->pos[i] += k * (target - m->pos[i]);
    }
}
