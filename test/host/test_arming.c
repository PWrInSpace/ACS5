// Arming gate: when the roll controller is allowed to drive the canards (one-way per flight).
#include <string.h>

#include "test_assert.h"
#include <stdio.h>

#include "flight/arming.h"
#include "utils/control_rate.h"

/* One second of control ticks: longer than any gate under test. */

static ctrl_arm_config_t test_cfg(void)
{
    ctrl_arm_config_t c = ctrl_arm_config_default();
    c.min_altitude_m = 100.0f;
    return c;
}

/* Flies the gate forward n ticks in one flight state and returns the last
 * enable decision. */
static bool run(ctrl_arm_t *a, flight_state_t st, float alt, bool datum, int ticks)
{
    bool en = false;
    for (int i = 0; i < ticks; i++) {
        ctrl_arm_input_t in = { .flight_state = st, .alt_m = alt,
                                .baro_datum_set = datum };
        en = ctrl_arm_step(a, &in);
    }
    return en;
}

/* Altitude alone never arms on the pad, whatever the barometer reads. */
static void test_never_arms_before_free_flight(void)
{
    ctrl_arm_config_t cfg = test_cfg();
    ctrl_arm_t a;
    ctrl_arm_init(&a, &cfg);

    CHECK(!run(&a, FLIGHT_STATE_STANDBY, 5000.0f, true, SEC_TO_TICKS(1.0f)));
    CHECK(!run(&a, FLIGHT_STATE_ACCELERATION, 5000.0f, true, SEC_TO_TICKS(1.0f)));
    CHECK(a.state == CTRL_ARM_PREARM);
}

/* Arming waits for the canard lock servo (about 200 ms of travel) to release. */
static void test_waits_for_the_canard_lock_to_clear(void)
{
    ctrl_arm_config_t cfg = test_cfg();
    ctrl_arm_t a;
    ctrl_arm_init(&a, &cfg);

    CHECK(!run(&a, FLIGHT_STATE_FREE_FLIGHT, 200.0f, true,
                (int)cfg.lock_travel_ticks - 1));
    CHECK(run(&a, FLIGHT_STATE_FREE_FLIGHT, 200.0f, true, 2));
    CHECK(a.state == CTRL_ARM_ARMED);
}

/* Without a ground datum the altitude is not AGL, so the gate stays closed. */
static void test_requires_a_baro_datum(void)
{
    ctrl_arm_config_t cfg = test_cfg();
    ctrl_arm_t a;
    ctrl_arm_init(&a, &cfg);

    CHECK(!run(&a, FLIGHT_STATE_FREE_FLIGHT, 200.0f, false, SEC_TO_TICKS(1.0f)));
    CHECK(a.state == CTRL_ARM_PREARM);
}

static void test_respects_the_altitude_floor(void)
{
    ctrl_arm_config_t cfg = test_cfg();
    ctrl_arm_t a;
    ctrl_arm_init(&a, &cfg);

    CHECK(!run(&a, FLIGHT_STATE_FREE_FLIGHT, 50.0f, true, SEC_TO_TICKS(1.0f)));
    CHECK(run(&a, FLIGHT_STATE_FREE_FLIGHT, 150.0f, true, 1));
}

/* The altitude floor is checked only on the way in; later dips do not disarm. */
static void test_altitude_noise_after_arming_does_not_disarm(void)
{
    ctrl_arm_config_t cfg = test_cfg();
    ctrl_arm_t a;
    ctrl_arm_init(&a, &cfg);

    CHECK(run(&a, FLIGHT_STATE_FREE_FLIGHT, 150.0f, true, SEC_TO_TICKS(1.0f)));
    CHECK(run(&a, FLIGHT_STATE_FREE_FLIGHT, 20.0f, true, 1));
    CHECK(run(&a, FLIGHT_STATE_FREE_FLIGHT, 150.0f, true, 1));
    CHECK(a.state == CTRL_ARM_ARMED);
}

/* Leaving FREE_FLIGHT (apogee) disarms. */
static void test_disarms_at_apogee_and_never_rearms(void)
{
    ctrl_arm_config_t cfg = test_cfg();
    ctrl_arm_t a;
    ctrl_arm_init(&a, &cfg);

    CHECK(run(&a, FLIGHT_STATE_FREE_FLIGHT, 200.0f, true, SEC_TO_TICKS(1.0f)));
    CHECK(!run(&a, FLIGHT_STATE_FALLING, 200.0f, true, 1));
    CHECK(a.state == CTRL_ARM_SPENT);

    /* Disarm is permanent, even if FREE_FLIGHT is reported again. */
    CHECK(!run(&a, FLIGHT_STATE_FREE_FLIGHT, 200.0f, true, SEC_TO_TICKS(1.0f)));
    CHECK(a.state == CTRL_ARM_SPENT);
}

static void test_state_names(void)
{
    CHECK(strcmp(ctrl_arm_state_name(CTRL_ARM_ARMED), "ARMED") == 0);
    CHECK(strcmp(ctrl_arm_state_name((ctrl_arm_state_t)7), "UNKNOWN") == 0);
}

int main(void)
{
    test_never_arms_before_free_flight();
    test_waits_for_the_canard_lock_to_clear();
    test_requires_a_baro_datum();
    test_respects_the_altitude_floor();
    test_altitude_noise_after_arming_does_not_disarm();
    test_disarms_at_apogee_and_never_rearms();
    test_state_names();
    return test_report("arming");
}
