/* Canard servo model for the host simulator: slew-limited setpoint, first-order lag. */
#pragma once

typedef struct {
    double tau_s, slew_rads, max_rad;  /* lag time constant, setpoint slew rate, deflection limit */
    double cmd[4], pos[4];             /* slew-limited setpoint and horn position of canard i, rad */
} servo_model_t;

/* Advances every canard by dt_s toward cmd_rad[i], clamped to max_rad. */
void servo_model_step(servo_model_t *m, const float cmd_rad[4], double dt_s);
