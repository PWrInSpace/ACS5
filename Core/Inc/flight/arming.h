#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "flight/flight_sm.h"

/* Canard lock command and the gate on the controller driving the canards; arming is one-way per flight.
 * Why launch confirmation, not altitude, is the trigger: docs/design.md#arming-trigger */
typedef enum
{
    CTRL_ARM_PREARM = 0,
    CTRL_ARM_ARMED  = 1,
    CTRL_ARM_SPENT  = 2,
} ctrl_arm_state_t;

/* Short upper-case name for console output; "UNKNOWN" for an out-of-range value. */
const char *ctrl_arm_state_name(ctrl_arm_state_t s);

typedef struct
{
    uint32_t lock_travel_ticks; /* canard lock needs this long to clear before
                                   the servos may push against it */
    float min_altitude_m;       /* AGL floor; a ground interlock, not a trigger */
} ctrl_arm_config_t;

ctrl_arm_config_t ctrl_arm_config_default(void);

typedef struct
{
    flight_state_t flight_state;
    bool launch_confirmed; /* flight_sm_t.launch_confirmed */
    float alt_m;           /* AGL, meaningless without the datum */
    bool baro_datum_set;   /* ground reference captured */
} ctrl_arm_input_t;

typedef struct
{
    ctrl_arm_config_t cfg;
    ctrl_arm_state_t state;
    uint32_t lock_open_ticks; /* ticks the lock has been open, this one included; 0 in STANDBY */
    bool roll_hold;           /* last tick stepped: lock cleared in flight, not yet armed */
} ctrl_arm_t;

void ctrl_arm_init(ctrl_arm_t *a, const ctrl_arm_config_t *cfg);

/* One control tick. Returns true while ARMED, when the canards may be driven. */
bool ctrl_arm_step(ctrl_arm_t *a, const ctrl_arm_input_t *in);

/* Canard lock command for the last tick stepped: open outside STANDBY. */
bool ctrl_arm_lock_open(const ctrl_arm_t *a);

/* For the last tick stepped: PREARM in ACCELERATION or FREE_FLIGHT with the lock cleared, the baro datum
 * set and the altitude floor passed, when the canards may hold the roll rate before arming:
 * docs/design.md#roll-hold-before-arming */
bool ctrl_arm_roll_hold(const ctrl_arm_t *a);
