#include "criteria.h"

#include <math.h>
#include <string.h>

#include "config/airframe.h"

#define PROFILE_PHASES "VERTICAL,TILT,HOLD,RETURN"
#define MAX_MACH       0.8

#define NOMINAL_PRE_TILT_MAX_DEG  2.0
#define NOMINAL_TILT_TOL_DEG      2.0
#define NOMINAL_DIR_TOL_DEG       5.0
#define NOMINAL_RETURN_MAX_S      2.0
#define NOMINAL_ROLL_RATE_MAX_DPS 30.0
#define NOMINAL_SATURATION_MAX    0.20

typedef struct
{
    FILE *report;
    const char *table;
    bool ok;
} checker_t;

/* Records criterion `name` as held when cond; otherwise reports it with the measured value. */
static void check(checker_t *c, bool cond, const char *name, const char *key, double value)
{
    if (cond) return;
    c->ok = false;
    if (isnan(value))
        fprintf(c->report, "sim6dof: %s: %s: %s not measured\n", c->table, name, key);
    else
        fprintf(c->report, "sim6dof: %s: %s: %s %.3f\n", c->table, name, key, value);
}

/* Pad readiness, arming, the full profile, Mach and finiteness: required of every run. */
static void check_run_completed(checker_t *c, const run_metrics_t *m)
{
    check(c, m->pad_ready, "calibration and baro datum before ignition", "pad_ready", m->pad_ready);
    check(c, !isnan(m->arm_t_s), "armed", "arm_t_s", m->arm_t_s);
    if (strcmp(m->phases, PROFILE_PHASES) != 0) {
        c->ok = false;
        fprintf(c->report, "sim6dof: %s: profile: phases %s, expected " PROFILE_PHASES "\n", c->table,
                m->phases[0] ? m->phases : "none");
    }
    check(c, m->max_mach <= MAX_MACH, "Mach at most 0.8", "max_mach", m->max_mach);
    check(c, m->nonfinite_ticks == 0, "finite values", "nonfinite_ticks", (double)m->nonfinite_ticks);
}

bool criteria_nominal(const run_metrics_t *m, FILE *report)
{
    checker_t c = {report, "nominal", true};
    check_run_completed(&c, m);
    const double tilt = AIRFRAME_TILT_ANGLE_DEG;
    check(&c, m->pre_tilt_max_deg <= NOMINAL_PRE_TILT_MAX_DEG, "vertical before the pitch-over",
          "pre_tilt_max_deg", m->pre_tilt_max_deg);
    check(&c, m->hold_tilt_min_deg >= tilt - NOMINAL_TILT_TOL_DEG, "tilt held to burnout",
          "hold_tilt_min_deg", m->hold_tilt_min_deg);
    check(&c, m->hold_tilt_max_deg <= tilt + NOMINAL_TILT_TOL_DEG, "tilt held to burnout",
          "hold_tilt_max_deg", m->hold_tilt_max_deg);
    check(&c, fabs(m->burnout_dir_err_deg) <= NOMINAL_DIR_TOL_DEG, "tilt direction", "burnout_dir_err_deg",
          m->burnout_dir_err_deg);
    check(&c, m->return_t_s <= NOMINAL_RETURN_MAX_S, "return to vertical", "return_t_s", m->return_t_s);
    check(&c, m->max_roll_rate_dps <= NOMINAL_ROLL_RATE_MAX_DPS, "roll rate", "max_roll_rate_dps",
          m->max_roll_rate_dps);
    check(&c, m->saturation_frac <= NOMINAL_SATURATION_MAX, "canard saturation", "saturation_frac",
          m->saturation_frac);
    return c.ok;
}
