/* Canard lock command and arming gate: when the controller may drive the canards (one-way per flight). */
#include <math.h>
#include <string.h>

#include "test_assert.h"

#include "flight/arming.h"
#include "utils/control_rate.h"

static ctrl_arm_t fresh_gate(void)
{
    ctrl_arm_t a;
    ctrl_arm_init(&a);
    return a;
}

/* Powered flight with every arming condition met. */
static ctrl_arm_input_t ready(void)
{
    return (ctrl_arm_input_t){.flight_state     = FLIGHT_STATE_ACCELERATION,
                              .launch_confirmed = true,
                              .alt_m            = 31.0f,
                              .baro_datum_set   = true};
}

static ctrl_arm_input_t ready_in(flight_state_t st)
{
    ctrl_arm_input_t in = ready();
    in.flight_state     = st;
    return in;
}

/* Steps the gate n ticks on one input and returns the last mode. */
static att_ctrl_mode_t run_mode(ctrl_arm_t *a, ctrl_arm_input_t in, int ticks)
{
    att_ctrl_mode_t mode = ATT_CTRL_MODE_OFF;
    for (int i = 0; i < ticks; i++) mode = ctrl_arm_step(a, &in);
    return mode;
}

/* As run_mode; true when the last tick was ARMED. */
static bool run(ctrl_arm_t *a, ctrl_arm_input_t in, int ticks)
{
    return run_mode(a, in, ticks) == ATT_CTRL_MODE_ARMED;
}

/* A jolt on the pad opens the lock but never arms; back in STANDBY the lock closes. */
static void test_false_launch_opens_the_lock_without_arming(void)
{
    ctrl_arm_t a = fresh_gate();
    CHECK(!ctrl_arm_lock_open(&a));

    const ctrl_arm_input_t pad = {
        .flight_state = FLIGHT_STATE_STANDBY, .alt_m = 0.0f, .baro_datum_set = true};
    CHECK(!run(&a, pad, (int)SEC_TO_TICKS(1.0f)));
    CHECK(!ctrl_arm_lock_open(&a));

    ctrl_arm_input_t jolt = pad;
    jolt.flight_state     = FLIGHT_STATE_ACCELERATION;
    CHECK(!run(&a, jolt, 1));
    CHECK(ctrl_arm_lock_open(&a));
    CHECK(!run(&a, jolt, (int)SEC_TO_TICKS(1.0f)));
    CHECK(ctrl_arm_lock_open(&a));
    CHECK(a.state == CTRL_ARM_PREARM);

    CHECK(!run(&a, pad, 1));
    CHECK(!ctrl_arm_lock_open(&a));
    CHECK(a.state == CTRL_ARM_PREARM);
}

static void test_never_arms_in_standby(void)
{
    ctrl_arm_t a        = fresh_gate();
    ctrl_arm_input_t in = ready_in(FLIGHT_STATE_STANDBY);
    in.alt_m            = 5000.0f;
    CHECK(!run(&a, in, (int)SEC_TO_TICKS(2.0f)));
    CHECK(!ctrl_arm_lock_open(&a));
    CHECK(a.state == CTRL_ARM_PREARM);
}

/* Arms on the first tick launch confirmation arrives, the other conditions long met. */
static void test_waits_for_launch_confirmation(void)
{
    ctrl_arm_t a        = fresh_gate();
    ctrl_arm_input_t in = ready();
    in.launch_confirmed = false;
    CHECK(!run(&a, in, (int)SEC_TO_TICKS(2.0f)));
    CHECK(a.state == CTRL_ARM_PREARM);
    CHECK(run(&a, ready(), 1));
    CHECK(a.state == CTRL_ARM_ARMED);
}

static void test_respects_the_altitude_floor(void)
{
    ctrl_arm_t a        = fresh_gate();
    ctrl_arm_input_t in = ready();
    in.alt_m            = nextafterf(ctrl_arm_config.min_altitude_m, 0.0f);
    CHECK(!run(&a, in, (int)SEC_TO_TICKS(2.0f)));
    in.alt_m = ctrl_arm_config.min_altitude_m;
    CHECK(run(&a, in, 1));
}

static void test_nan_altitude_never_arms(void)
{
    ctrl_arm_t a        = fresh_gate();
    ctrl_arm_input_t in = ready();
    in.alt_m            = nanf("");
    CHECK(!run(&a, in, (int)SEC_TO_TICKS(2.0f)));
    CHECK(a.state == CTRL_ARM_PREARM);
}

/* Without a ground datum the altitude is not AGL, so the gate stays closed. */
static void test_requires_a_baro_datum(void)
{
    ctrl_arm_t a        = fresh_gate();
    ctrl_arm_input_t in = ready();
    in.baro_datum_set   = false;
    CHECK(!run(&a, in, (int)SEC_TO_TICKS(2.0f)));
    CHECK(run(&a, ready(), 1));
}

/* Arms once lock_travel_ticks have passed since the tick the lock was commanded open. */
static void test_waits_for_the_canard_lock_to_clear(void)
{
    ctrl_arm_t a = fresh_gate();
    CHECK(!run(&a, ready(), (int)ctrl_arm_config.lock_travel_ticks));
    CHECK(run(&a, ready(), 1));
}

/* A false launch that closed the lock restarts the travel time at the next launch detection. */
static void test_lock_travel_restarts_after_a_false_launch(void)
{
    ctrl_arm_t a          = fresh_gate();
    ctrl_arm_input_t jolt = ready();
    jolt.launch_confirmed = false;
    CHECK(!run(&a, jolt, (int)SEC_TO_TICKS(2.0f)));
    CHECK(!run(&a, ready_in(FLIGHT_STATE_STANDBY), 1));

    CHECK(!run(&a, ready(), (int)ctrl_arm_config.lock_travel_ticks));
    CHECK(run(&a, ready(), 1));
}

/* A floor first crossed after burnout still arms, in FREE_FLIGHT. */
static void test_arms_in_free_flight_when_the_floor_is_late(void)
{
    ctrl_arm_t a        = fresh_gate();
    ctrl_arm_input_t in = ready();
    in.alt_m            = 10.0f;
    CHECK(!run(&a, in, (int)SEC_TO_TICKS(2.0f)));
    in.flight_state = FLIGHT_STATE_FREE_FLIGHT;
    CHECK(!run(&a, in, (int)SEC_TO_TICKS(1.0f)));
    in.alt_m = 15.0f;
    CHECK(run(&a, in, 1));
    CHECK(a.state == CTRL_ARM_ARMED);
}

/* Armed through burnout; leaving FREE_FLIGHT spends the gate for good. */
static void test_spent_at_falling_and_never_rearms(void)
{
    ctrl_arm_t a = fresh_gate();
    CHECK(run(&a, ready(), (int)SEC_TO_TICKS(1.0f)));
    CHECK(run(&a, ready_in(FLIGHT_STATE_FREE_FLIGHT), (int)SEC_TO_TICKS(1.0f)));

    CHECK(!run(&a, ready_in(FLIGHT_STATE_FALLING), 1));
    CHECK(a.state == CTRL_ARM_SPENT);
    CHECK(ctrl_arm_lock_open(&a));

    CHECK(!run(&a, ready(), (int)SEC_TO_TICKS(1.0f)));
    CHECK(!run(&a, ready_in(FLIGHT_STATE_FREE_FLIGHT), (int)SEC_TO_TICKS(1.0f)));
    CHECK(a.state == CTRL_ARM_SPENT);
}

/* The altitude floor is checked only on the way in; later dips do not disarm. */
static void test_altitude_dip_after_arming_does_not_disarm(void)
{
    ctrl_arm_t a = fresh_gate();
    CHECK(run(&a, ready(), (int)SEC_TO_TICKS(1.0f)));

    ctrl_arm_input_t low = ready();
    low.alt_m            = 5.0f;
    CHECK(run(&a, low, 1));
    low.flight_state = FLIGHT_STATE_FREE_FLIGHT;
    CHECK(run(&a, low, 1));
    CHECK(a.state == CTRL_ARM_ARMED);
}

static void test_state_names(void)
{
    CHECK(strcmp(ctrl_arm_state_name(CTRL_ARM_ARMED), "ARMED") == 0);
    CHECK(strcmp(ctrl_arm_state_name((ctrl_arm_state_t)7), "UNKNOWN") == 0);
}

static void test_never_arms_in_recovery(void)
{
    ctrl_arm_t a = fresh_gate();
    CHECK(run_mode(&a, ready_in(FLIGHT_STATE_RECOVERY), (int)SEC_TO_TICKS(2.0f)) == ATT_CTRL_MODE_OFF);
    CHECK(a.state == CTRL_ARM_PREARM);
}

static void test_lock_count_saturates_open(void)
{
    ctrl_arm_t a        = fresh_gate();
    a.lock_open_ticks   = UINT32_MAX - 1u;
    ctrl_arm_input_t in = ready_in(FLIGHT_STATE_FREE_FLIGHT);
    run(&a, in, 3);
    CHECK(a.lock_open_ticks == UINT32_MAX);
    CHECK(ctrl_arm_lock_open(&a));
}

static ctrl_arm_input_t climbing_unconfirmed(void)
{
    ctrl_arm_input_t in = ready();
    in.launch_confirmed = false;
    return in;
}

/* Roll hold starts on the tick the lock has cleared and gives way to arming. */
static void test_roll_hold_from_lock_clear_to_arming(void)
{
    ctrl_arm_t a        = fresh_gate();
    ctrl_arm_input_t in = climbing_unconfirmed();
    CHECK(run_mode(&a, in, (int)ctrl_arm_config.lock_travel_ticks) == ATT_CTRL_MODE_OFF);
    CHECK(run_mode(&a, in, 1) == ATT_CTRL_MODE_ROLL_HOLD);
    in.launch_confirmed = true;
    CHECK(run_mode(&a, in, 1) == ATT_CTRL_MODE_ARMED);
}

static void test_roll_hold_ends_back_in_standby(void)
{
    ctrl_arm_t a = fresh_gate();
    CHECK(run_mode(&a, climbing_unconfirmed(), (int)ctrl_arm_config.lock_travel_ticks + 5) ==
          ATT_CTRL_MODE_ROLL_HOLD);
    CHECK(run_mode(&a, ready_in(FLIGHT_STATE_STANDBY), 1) == ATT_CTRL_MODE_OFF);
}

/* The altitude floor and the baro datum gate roll hold as they gate arming. */
static void test_roll_hold_keeps_the_ground_interlocks(void)
{
    ctrl_arm_t a        = fresh_gate();
    ctrl_arm_input_t in = climbing_unconfirmed();
    in.alt_m            = ctrl_arm_config.min_altitude_m - 1.0f;
    CHECK(run_mode(&a, in, (int)ctrl_arm_config.lock_travel_ticks + 5) == ATT_CTRL_MODE_OFF);
    in.alt_m          = ctrl_arm_config.min_altitude_m + 1.0f;
    in.baro_datum_set = false;
    CHECK(run_mode(&a, in, 1) == ATT_CTRL_MODE_OFF);
}

static void test_no_roll_hold_while_falling(void)
{
    ctrl_arm_t a             = fresh_gate();
    ctrl_arm_input_t falling = ready_in(FLIGHT_STATE_FALLING);
    falling.launch_confirmed = false;
    CHECK(run_mode(&a, falling, (int)ctrl_arm_config.lock_travel_ticks + 5) == ATT_CTRL_MODE_OFF);
}

/* Safe mode: through a whole flight the lock stays closed and the controller stays off. */
static void test_inhibited_gate_never_opens_or_arms(void)
{
    ctrl_arm_t a = fresh_gate();
    ctrl_arm_inhibit(&a);
    static const flight_state_t flight[] = {FLIGHT_STATE_ACCELERATION, FLIGHT_STATE_FREE_FLIGHT,
                                            FLIGHT_STATE_FALLING};
    for (size_t i = 0; i < sizeof flight / sizeof flight[0]; i++) {
        CHECK(run_mode(&a, ready_in(flight[i]), (int)ctrl_arm_config.lock_travel_ticks + 5) ==
              ATT_CTRL_MODE_OFF);
        CHECK(!ctrl_arm_lock_open(&a));
    }
    CHECK(a.state == CTRL_ARM_PREARM);
}

int main(void)
{
    test_false_launch_opens_the_lock_without_arming();
    test_never_arms_in_standby();
    test_waits_for_launch_confirmation();
    test_respects_the_altitude_floor();
    test_nan_altitude_never_arms();
    test_requires_a_baro_datum();
    test_waits_for_the_canard_lock_to_clear();
    test_lock_travel_restarts_after_a_false_launch();
    test_arms_in_free_flight_when_the_floor_is_late();
    test_spent_at_falling_and_never_rearms();
    test_altitude_dip_after_arming_does_not_disarm();
    test_state_names();
    test_roll_hold_from_lock_clear_to_arming();
    test_roll_hold_ends_back_in_standby();
    test_roll_hold_keeps_the_ground_interlocks();
    test_no_roll_hold_while_falling();
    test_never_arms_in_recovery();
    test_lock_count_saturates_open();
    test_inhibited_gate_never_opens_or_arms();
    return test_report("arming");
}
