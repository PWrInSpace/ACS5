#include "sensor_drivers/servos/servo_t75.h"
#include "tim.h"    /* CubeMX-generated, declares htim3 */

/* Fin n -> Meteor servo header J4 CH(n+2); J4 CH1 has no MCU pin, CH6 is the canard lock. */
static const uint32_t kFinToHalChannel[SERVO_T75_FIN_COUNT] = {
    TIM_CHANNEL_4,   /* fin 0 - PB1 */
    TIM_CHANNEL_3,   /* fin 1 - PB0 */
    TIM_CHANNEL_2,   /* fin 2 - PA7 */
    TIM_CHANNEL_1,   /* fin 3 - PA6 */
};

static void set_pwm_pulse(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t pulse_us)
{
    __HAL_TIM_SET_COMPARE(htim, channel, pulse_us);
}

bool servo_bank_t75_init(servo_bank_t75_t *self, TIM_HandleTypeDef *htim,
                         const servo_t75_config_t *cfg)
{
    if (htim == NULL) return false;

    self->htim        = htim;
    self->cfg         = *cfg;
    self->initialized = true;
    self->armed       = false;

    for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; ++i)
    {
        self->target_us[i]  = self->cfg.neutral_us[i];
        self->current_us[i] = self->cfg.neutral_us[i];
    }

    /* TIM3 is configured by MX_TIM3_Init(); channels start with no pulse until arm(). */
    bool ok = true;
    for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; ++i)
    {
        ok &= HAL_TIM_PWM_Start(self->htim, kFinToHalChannel[i]) == HAL_OK;
        set_pwm_pulse(self->htim, kFinToHalChannel[i], 0U);  /* no pulse until armed */
    }

    return ok;
}

void servo_bank_t75_arm(servo_bank_t75_t *self)
{
    if (!self->initialized) return;
    self->armed = true;

    for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; ++i)
    {
        self->target_us[i]  = self->cfg.neutral_us[i];
        self->current_us[i] = self->cfg.neutral_us[i];
        set_pwm_pulse(self->htim, kFinToHalChannel[i], self->current_us[i]);
    }
}

void servo_bank_t75_set_angle_deg(servo_bank_t75_t *self, uint8_t fin_idx, float deg)
{
    if (!self->initialized || fin_idx >= SERVO_T75_FIN_COUNT) return;

    const servo_t75_limits_t lim = servo_t75_limits(&self->cfg, fin_idx);
    self->target_us[fin_idx] =
        servo_t75_angle_to_pulse_us(deg, &lim, self->cfg.max_angle_deg);
}

void servo_bank_t75_tick(servo_bank_t75_t *self, uint32_t dt_ms)
{
    if (!self->initialized) return;

    for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; ++i)
    {
        self->current_us[i] = servo_t75_slew_step(
            self->current_us[i], self->target_us[i], self->cfg.slew_us_per_ms, dt_ms);

        if (self->armed)
        {
            set_pwm_pulse(self->htim, kFinToHalChannel[i], self->current_us[i]);
        }
    }
}

uint16_t servo_bank_t75_current_pulse_us(const servo_bank_t75_t *self, uint8_t i)
{
    return (i < SERVO_T75_FIN_COUNT) ? self->current_us[i] : 0;
}
