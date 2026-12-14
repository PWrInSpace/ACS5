#include "flight/estimator_policy.h"

estimator_gates_t estimator_gates(flight_state_t state, bool calib_done)
{
    /* Only on the pad and under the chute does the accelerometer measure gravity. */
    const bool on_pad = (state == FLIGHT_STATE_STANDBY);
    return (estimator_gates_t){
        .corrections_inhibited = (state == FLIGHT_STATE_ACCELERATION || state == FLIGHT_STATE_FREE_FLIGHT ||
                                  state == FLIGHT_STATE_FALLING),
        .collecting_calib      = on_pad && !calib_done,
        .zupt_active           = on_pad,
    };
}

bool estimator_baro_vel_valid(flight_state_t state, bool baro_recent)
{
    if (!baro_recent) return false;
    switch (state) {
        case FLIGHT_STATE_FREE_FLIGHT:
        case FLIGHT_STATE_FALLING:     return true;
        /* flight_sm does not update baro_vel_z on the pad, in boost or under the chute. */
        default: return false;
    }
}
