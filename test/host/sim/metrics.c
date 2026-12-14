#include "metrics.h"

#include <math.h>
#include <string.h>

#include "config/airframe.h"
#include "sim_math.h"
#include "utils/control_rate.h"

#define PRE_TILT_FROM_ARM_S 0.25
#define HOLD_FROM_ARM_S     1.0
#define ROLL_FROM_ARM_S     1.0
#define RETURNED_TILT_DEG   2.0
#define SATURATION_TOL_RAD  1e-4

void metrics_init(run_metrics_t *m, double burnout_t_s)
{
    *m = (run_metrics_t){
        .arm_t_s                = NAN,
        .pre_tilt_max_deg       = NAN,
        .hold_tilt_min_deg      = NAN,
        .hold_tilt_max_deg      = NAN,
        .burnout_tilt_deg       = NAN,
        .burnout_dir_err_deg    = NAN,
        .return_t_s             = NAN,
        .window_end_t_s         = NAN,
        .window_end_tilt_deg    = NAN,
        .max_roll_rate_dps      = NAN,
        .saturation_frac        = NAN,
        .max_mach               = NAN,
        .gyro_bias_residual_dps = NAN,
        .burnout_t_s            = burnout_t_s,
        .dir_w                  = {NAN, NAN},
        .last_above_t_s         = NAN,
        .phase                  = ATT_CTRL_IDLE,
    };
}

void metrics_ignite(run_metrics_t *m, const plant_t *p, bool pad_ready, double gyro_bias_residual_dps)
{
    const double az     = AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG * SIM_DEG2RAD;
    const double v_b[3] = {cos(az), sin(az), 0.0};
    double v_w[3];
    dquat_rotate(p->q, v_b, v_w);
    const double h            = hypot(v_w[0], v_w[1]);
    m->dir_w[0]               = v_w[0] / h;
    m->dir_w[1]               = v_w[1] / h;
    m->pad_ready              = pad_ready;
    m->gyro_bias_residual_dps = gyro_bias_residual_dps;
    m->ignited                = true;
}

/* Body +Z of attitude q in world axes. */
static void body_axis_w(dquat_t q, double out[3])
{
    static const double z_b[3] = {0.0, 0.0, 1.0};
    dquat_rotate(q, z_b, out);
}

/* Angle of body +Z from world up, deg. */
static double tilt_deg(dquat_t q)
{
    double z_w[3];
    body_axis_w(q, z_w);
    return atan2(hypot(z_w[0], z_w[1]), z_w[2]) / SIM_DEG2RAD;
}

/* Azimuth of the body +Z lean from the world-horizontal direction dir, deg in [-180, 180]. */
static double tilt_azimuth_deg(dquat_t q, const double dir[2])
{
    double z_w[3];
    body_axis_w(q, z_w);
    return remainder(atan2(z_w[1], z_w[0]) - atan2(dir[1], dir[0]), 2.0 * SIM_PI) / SIM_DEG2RAD;
}

static bool any_saturated(const flight_core_output_t *out)
{
    const double limit = AIRFRAME_MAX_DEFLECTION_DEG * SIM_DEG2RAD - SATURATION_TOL_RAD;
    for (int i = 0; i < CANARD_COUNT; i++)
        if (fabs((double)out->fin_cmd_rad[i]) >= limit) return true;
    return false;
}

static void append_phase(char *list, size_t size, const char *name)
{
    const size_t len = strlen(list);
    snprintf(list + len, size - len, "%s%s", len ? "," : "", name);
}

static void close_window(run_metrics_t *m, double t, double tilt)
{
    m->window_closed       = true;
    m->window_end_t_s      = t;
    m->window_end_tilt_deg = tilt;
    if (m->window_ticks > 0) m->saturation_frac = (double)m->saturated_ticks / (double)m->window_ticks;
    if (tilt < RETURNED_TILT_DEG && t >= m->burnout_t_s)
        m->return_t_s = isnan(m->last_above_t_s) ? 0.0 : m->last_above_t_s + SIM_TICK_S - m->burnout_t_s;
}

void metrics_tick(run_metrics_t *m, const plant_t *p, const flight_core_t *core,
                  const flight_core_output_t *out, bool finite)
{
    if (!finite) m->nonfinite_ticks++;
    if (!m->ignited) return;

    const double t    = p->t_s;
    const double tilt = tilt_deg(p->q);
    m->max_mach       = fmax(m->max_mach, p->diag.mach);
    if (isnan(m->arm_t_s) && core->arm.state == CTRL_ARM_ARMED) m->arm_t_s = t;
    const bool armed = !isnan(m->arm_t_s);

    const att_ctrl_phase_t phase = att_ctrl_reported_phase(&core->ctrl);
    const bool tilt_entry        = phase == ATT_CTRL_TILT && m->phase != ATT_CTRL_TILT;
    if (phase != m->phase) {
        m->phase = phase;
        if (m->phase != ATT_CTRL_IDLE && m->phase != ATT_CTRL_ROLL_HOLD)
            append_phase(m->phases, sizeof m->phases, att_ctrl_phase_name(m->phase));
    }
    if (m->window_closed) return;

    if (armed && !m->tilt_started && (tilt_entry || t >= m->arm_t_s + PRE_TILT_FROM_ARM_S))
        m->pre_tilt_max_deg = fmax(m->pre_tilt_max_deg, tilt);
    if (tilt_entry) m->tilt_started = true;
    if (armed && t >= m->arm_t_s + HOLD_FROM_ARM_S && t < m->burnout_t_s) {
        m->hold_tilt_min_deg = fmin(m->hold_tilt_min_deg, tilt);
        m->hold_tilt_max_deg = fmax(m->hold_tilt_max_deg, tilt);
    }
    if (t >= m->burnout_t_s && isnan(m->burnout_tilt_deg)) {
        m->burnout_tilt_deg    = tilt;
        m->burnout_dir_err_deg = tilt_azimuth_deg(p->q, m->dir_w);
    }
    if (armed && t >= m->arm_t_s + ROLL_FROM_ARM_S)
        m->max_roll_rate_dps = fmax(m->max_roll_rate_dps, fabs(p->w_b[2]) / SIM_DEG2RAD);
    if (armed) {
        m->window_ticks++;
        if (any_saturated(out)) m->saturated_ticks++;
    }
    if (t >= m->burnout_t_s && tilt >= RETURNED_TILT_DEG) m->last_above_t_s = t;

    const bool past_apogee = !p->on_rail && p->vel_w[2] <= 0.0;
    if ((t >= m->burnout_t_s && p->diag.qbar_pa < AIRFRAME_QBAR_FLOOR_PA) || past_apogee)
        close_window(m, t, tilt);
}

void metrics_print(FILE *f, const run_metrics_t *m)
{
    fprintf(f, "pad_ready %d\n", m->pad_ready);
    fprintf(f, "gyro_bias_residual_dps %.6f\n", m->gyro_bias_residual_dps);
    fprintf(f, "arm_t_s %.6f\n", m->arm_t_s);
    fprintf(f, "phases %s\n", m->phases[0] ? m->phases : "none");
    fprintf(f, "pre_tilt_max_deg %.6f\n", m->pre_tilt_max_deg);
    fprintf(f, "hold_tilt_min_deg %.6f\n", m->hold_tilt_min_deg);
    fprintf(f, "hold_tilt_max_deg %.6f\n", m->hold_tilt_max_deg);
    fprintf(f, "burnout_tilt_deg %.6f\n", m->burnout_tilt_deg);
    fprintf(f, "burnout_dir_err_deg %.6f\n", m->burnout_dir_err_deg);
    fprintf(f, "return_t_s %.6f\n", m->return_t_s);
    fprintf(f, "window_end_t_s %.6f\n", m->window_end_t_s);
    fprintf(f, "window_end_tilt_deg %.6f\n", m->window_end_tilt_deg);
    fprintf(f, "max_roll_rate_dps %.6f\n", m->max_roll_rate_dps);
    fprintf(f, "saturation_frac %.6f\n", m->saturation_frac);
    fprintf(f, "max_mach %.6f\n", m->max_mach);
    fprintf(f, "nonfinite_ticks %lu\n", m->nonfinite_ticks);
}
