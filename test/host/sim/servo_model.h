/* Canard servos for the host simulator: the firmware pulse path (servo_t75_math), then a first-order horn lag. */
#pragma once

#include <stdint.h>

#include "sensor_drivers/servos/servo_t75_math.h"

typedef struct
{
    servo_t75_config_t cfg;                 /* pulse mapping, limits and slew of the flight build */
    double tau_s;                           /* horn lag time constant */
    uint16_t pulse_us[SERVO_T75_FIN_COUNT]; /* slew-limited pulse of canard i */
    double pos[SERVO_T75_FIN_COUNT];        /* horn deflection of canard i, rad */
} servo_model_t;

/* Pulses at neutral, horns at zero. */
void servo_model_init(servo_model_t *m, double tau_s);

/* One firmware tick of dt_ms: cmd_rad[i] to a pulse, slew-limited, as the flight task drives the bank. */
void servo_model_command(servo_model_t *m, const float cmd_rad[SERVO_T75_FIN_COUNT], uint32_t dt_ms);

/* Advances every horn by dt_s toward the deflection its pulse commands. */
void servo_model_step(servo_model_t *m, double dt_s);
