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

#define DISPERSED_TILT_TOL_DEG       3.0
#define DISPERSED_DIR_TOL_DEG        10.0
#define DISPERSED_WINDOW_END_MAX_DEG 5.0
#define DISPERSED_SATURATION_MAX     0.20
#define DISPERSED_GYRO_BIAS_MAX_DPS  0.05

typedef struct
{
    FILE *report;
    const char *table;
    bool ok;
} checker_t;

/* Records criterion `name` as held when cond; otherwise reports the measured value against `want limit`. */
static void check(checker_t *c, bool cond, const char *name, const char *key, double value, const char *want,
                  double limit)
{
    if (cond) return;
    c->ok = false;
    if (isnan(value))
        fprintf(c->report, "sim6dof: %s: %s: %s not measured\n", c->table, name, key);
    else
        fprintf(c->report, "sim6dof: %s: %s: %s %.4g, required %s %g\n", c->table, name, key, value, want,
                limit);
}

/* Pad readiness, arming, the full profile, Mach and finiteness: required of every run. */
static void check_run_completed(checker_t *c, const run_metrics_t *m)
{
    check(c, m->pad_ready, "calibration and baro datum before ignition", "pad_ready", m->pad_ready, "==", 1);
    check(c, !isnan(m->arm_t_s), "armed", "arm_t_s", m->arm_t_s, "", 0);
    if (strcmp(m->phases, PROFILE_PHASES) != 0) {
        c->ok = false;
        fprintf(c->report, "sim6dof: %s: profile: phases %s, expected " PROFILE_PHASES "\n", c->table,
                m->phases[0] ? m->phases : "none");
    }
    check(c, m->max_mach <= MAX_MACH, "Mach", "max_mach", m->max_mach, "<=", MAX_MACH);
    check(c, m->nonfinite_ticks == 0, "finite values", "nonfinite_ticks", (double)m->nonfinite_ticks,
          "==", 0);
}

bool criteria_nominal(const run_metrics_t *m, FILE *report)
{
    checker_t c = {report, "nominal", true};
    check_run_completed(&c, m);
    const double tilt = AIRFRAME_TILT_ANGLE_DEG;
    check(&c, m->pre_tilt_max_deg <= NOMINAL_PRE_TILT_MAX_DEG, "vertical before the pitch-over",
          "pre_tilt_max_deg", m->pre_tilt_max_deg, "<=", NOMINAL_PRE_TILT_MAX_DEG);
    check(&c, m->hold_tilt_min_deg >= tilt - NOMINAL_TILT_TOL_DEG, "tilt held to burnout",
          "hold_tilt_min_deg", m->hold_tilt_min_deg, ">=", tilt - NOMINAL_TILT_TOL_DEG);
    check(&c, m->hold_tilt_max_deg <= tilt + NOMINAL_TILT_TOL_DEG, "tilt held to burnout",
          "hold_tilt_max_deg", m->hold_tilt_max_deg, "<=", tilt + NOMINAL_TILT_TOL_DEG);
    check(&c, fabs(m->burnout_dir_err_deg) <= NOMINAL_DIR_TOL_DEG, "tilt direction", "burnout_dir_err_deg",
          m->burnout_dir_err_deg, "|value| <=", NOMINAL_DIR_TOL_DEG);
    check(&c, m->return_t_s <= NOMINAL_RETURN_MAX_S, "return to vertical", "return_t_s", m->return_t_s,
          "<=", NOMINAL_RETURN_MAX_S);
    check(&c, m->max_roll_rate_dps <= NOMINAL_ROLL_RATE_MAX_DPS, "roll rate", "max_roll_rate_dps",
          m->max_roll_rate_dps, "<=", NOMINAL_ROLL_RATE_MAX_DPS);
    check(&c, m->saturation_frac <= NOMINAL_SATURATION_MAX, "canard saturation", "saturation_frac",
          m->saturation_frac, "<=", NOMINAL_SATURATION_MAX);
    return c.ok;
}

/* Writes "pass_<key> 0|1" for the criterion checked since the last call and restarts the checker. */
static bool emit(checker_t *c, FILE *out, const char *key)
{
    const bool ok = c->ok;
    fprintf(out, "pass_%s %d\n", key, ok);
    c->ok = true;
    return ok;
}

bool criteria_dispersed(const run_metrics_t *m, FILE *out, FILE *report)
{
    checker_t c    = {report, "dispersed", true};
    const double t = AIRFRAME_TILT_ANGLE_DEG;
    bool all       = true;

    check_run_completed(&c, m);
    all &= emit(&c, out, "run_completed");

    check(&c, fabs(m->burnout_tilt_deg - t) <= DISPERSED_TILT_TOL_DEG, "burnout tilt", "burnout_tilt_deg",
          m->burnout_tilt_deg, "|value - tilt angle| <=", DISPERSED_TILT_TOL_DEG);
    check(&c, fabs(m->burnout_dir_err_deg) <= DISPERSED_DIR_TOL_DEG, "burnout direction",
          "burnout_dir_err_deg", m->burnout_dir_err_deg, "|value| <=", DISPERSED_DIR_TOL_DEG);
    all &= emit(&c, out, "burnout");

    check(&c, m->window_end_tilt_deg < m->burnout_tilt_deg, "window end below burnout tilt",
          "window_end_tilt_deg", m->window_end_tilt_deg, "< burnout tilt", m->burnout_tilt_deg);
    all &= emit(&c, out, "window_end_below_burnout");

    check(&c, m->window_end_tilt_deg <= DISPERSED_WINDOW_END_MAX_DEG, "window end tilt",
          "window_end_tilt_deg", m->window_end_tilt_deg, "<=", DISPERSED_WINDOW_END_MAX_DEG);
    all &= emit(&c, out, "window_end");

    check(&c, m->saturation_frac <= DISPERSED_SATURATION_MAX, "canard saturation", "saturation_frac",
          m->saturation_frac, "<=", DISPERSED_SATURATION_MAX);
    all &= emit(&c, out, "saturation");

    check(&c, m->gyro_bias_residual_dps <= DISPERSED_GYRO_BIAS_MAX_DPS, "gyro bias residual",
          "gyro_bias_residual_dps", m->gyro_bias_residual_dps, "<=", DISPERSED_GYRO_BIAS_MAX_DPS);
    all &= emit(&c, out, "gyro_bias");
    return all;
}
