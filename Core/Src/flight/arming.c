#include "flight/arming.h"
#include "config/airframe.h"
#include "utils/control_rate.h"

ctrl_arm_config_t ctrl_arm_config_default(void)
{
    return (ctrl_arm_config_t){
        .lock_travel_ticks = SEC_TO_TICKS(AIRFRAME_CANARD_LOCK_TRAVEL_S),
        /* A ground interlock, not a trigger: docs/design.md#altitude-floor */
        .min_altitude_m = AIRFRAME_ARM_MIN_ALTITUDE_M,
    };
}

void ctrl_arm_init(ctrl_arm_t *a, const ctrl_arm_config_t *cfg) { *a = (ctrl_arm_t){.cfg = *cfg}; }

void ctrl_arm_inhibit(ctrl_arm_t *a) { a->inhibited = true; }

/* ACCELERATION or FREE_FLIGHT: the only states the controller may be armed in. */
static bool powered_or_coasting(flight_state_t s)
{
    return s == FLIGHT_STATE_ACCELERATION || s == FLIGHT_STATE_FREE_FLIGHT;
}

att_ctrl_mode_t ctrl_arm_step(ctrl_arm_t *a, const ctrl_arm_input_t *in)
{
    const ctrl_arm_config_t *c = &a->cfg;
    if (a->inhibited) {
        a->lock_open_ticks = 0;
        return ATT_CTRL_MODE_OFF;
    }

    /* Saturating, so a wrap cannot command the lock closed in flight. */
    if (in->flight_state == FLIGHT_STATE_STANDBY)
        a->lock_open_ticks = 0;
    else if (a->lock_open_ticks < UINT32_MAX)
        a->lock_open_ticks++;

    /* The count includes the opening tick. */
    const bool lock_clear =
        powered_or_coasting(in->flight_state) && a->lock_open_ticks > c->lock_travel_ticks;
    const bool off_ground = in->baro_datum_set && in->alt_m >= c->min_altitude_m;
    switch (a->state) {
        case CTRL_ARM_PREARM:
            if (lock_clear && off_ground && in->launch_confirmed) a->state = CTRL_ARM_ARMED;
            break;

        case CTRL_ARM_ARMED:
            /* Altitude is not consulted: a baro error through the floor would disarm for good. */
            if (!powered_or_coasting(in->flight_state)) a->state = CTRL_ARM_SPENT;
            break;

        case CTRL_ARM_SPENT: break;
    }
    if (a->state == CTRL_ARM_ARMED) return ATT_CTRL_MODE_ARMED;
    if (a->state == CTRL_ARM_PREARM && lock_clear && off_ground) return ATT_CTRL_MODE_ROLL_HOLD;
    return ATT_CTRL_MODE_OFF;
}

bool ctrl_arm_lock_open(const ctrl_arm_t *a) { return a->lock_open_ticks > 0u; }

const char *ctrl_arm_state_name(ctrl_arm_state_t s)
{
    switch (s) {
        case CTRL_ARM_PREARM: return "PREARM";
        case CTRL_ARM_ARMED:  return "ARMED";
        case CTRL_ARM_SPENT:  return "SPENT";
        default:              return "UNKNOWN";
    }
}
