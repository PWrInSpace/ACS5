/* Closed-loop run metrics and the nominal criteria on synthetic tick streams. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../test_assert.h"

#include "config/airframe.h"
#include "criteria.h"
#include "metrics.h"
#include "sim_math.h"
#include "utils/control_rate.h"

#define DT_S      SIM_TICK_S
#define BURNOUT_S 3.5
#define ARM_S     1.0
#define TOL_S     (1.5 * DT_S)

typedef struct
{
    double tilt_deg, lean_az_deg, roll_rate_dps, qbar_pa, vel_up_mps;
    att_ctrl_phase_t phase;
    bool armed, saturated;
} tick_t;

/* Plant at t_s with body +Z leaning tilt_deg toward world azimuth lean_az_deg. */
static plant_t plant_at(double t_s, const tick_t *k)
{
    const double az      = k->lean_az_deg * SIM_DEG2RAD;
    const double axis[3] = {-sin(az), cos(az), 0.0};
    plant_t p            = {.t_s = t_s, .on_rail = t_s < 0.3};
    p.q                  = dquat_from_axis_angle(axis, k->tilt_deg * SIM_DEG2RAD);
    p.w_b[2]             = k->roll_rate_dps * SIM_DEG2RAD;
    p.vel_w[2]           = k->vel_up_mps;
    p.diag.qbar_pa       = k->qbar_pa;
    p.diag.mach          = 0.3;
    return p;
}

static void feed(run_metrics_t *m, double t_s, const tick_t *k)
{
    const plant_t p = plant_at(t_s, k);
    flight_core_t core;
    memset(&core, 0, sizeof core);
    core.arm.state  = k->armed ? CTRL_ARM_ARMED : CTRL_ARM_PREARM;
    core.ctrl.phase = k->phase;
    flight_core_output_t out;
    memset(&out, 0, sizeof out);
    if (k->saturated) out.fin_cmd_rad[2] = (float)(-AIRFRAME_MAX_DEFLECTION_DEG * SIM_DEG2RAD);
    metrics_tick(m, &p, &core, &out, true);
}

/* Vertical pad, ignition at 0. */
static void start(run_metrics_t *m)
{
    metrics_init(m, BURNOUT_S);
    const plant_t pad = plant_at(0.0, &(tick_t){0});
    metrics_ignite(m, &pad, true, 0.0);
}

/* A nominal profile: armed at 1 s, TILT at 1.25 s to 10 deg by 1.75 s, HOLD to burnout, RETURN
   linearly to 0 over return_s, qbar below the floor at 6 s; canards saturated from 1.0 to 1.5 s. */
static tick_t profile_tick(double t, double return_s)
{
    tick_t k = {.lean_az_deg   = AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG,
                .qbar_pa       = 20000.0,
                .vel_up_mps    = 100.0,
                .roll_rate_dps = 5.0};
    k.armed  = t >= ARM_S;
    if (!k.armed)
        k.phase = ATT_CTRL_IDLE;
    else if (t < ARM_S + 0.25)
        k.phase = ATT_CTRL_VERTICAL;
    else if (t < ARM_S + 0.75)
        k.phase = ATT_CTRL_TILT;
    else if (t < BURNOUT_S)
        k.phase = ATT_CTRL_HOLD;
    else
        k.phase = ATT_CTRL_RETURN;
    if (k.phase == ATT_CTRL_TILT) k.tilt_deg = 20.0 * (t - ARM_S - 0.25);
    if (k.phase == ATT_CTRL_HOLD) k.tilt_deg = 10.0;
    if (k.phase == ATT_CTRL_RETURN) k.tilt_deg = fmax(0.0, 10.0 * (1.0 - (t - BURNOUT_S) / return_s));
    k.saturated = t >= ARM_S && t < ARM_S + 0.5;
    if (t >= 6.0) k.qbar_pa = 100.0;
    return k;
}

static void fly_profile(run_metrics_t *m, double return_s, double end_s)
{
    start(m);
    for (int i = 0; i * DT_S < end_s; i++) {
        const double t = i * DT_S;
        const tick_t k = profile_tick(t, return_s);
        feed(m, t, &k);
    }
}

static void test_nominal_profile(void)
{
    run_metrics_t m;
    fly_profile(&m, 1.5, 7.0);
    CHECK_NEAR(m.arm_t_s, ARM_S, TOL_S);
    CHECK(strcmp(m.phases, "VERTICAL,TILT,HOLD,RETURN") == 0);
    CHECK_NEAR(m.pre_tilt_max_deg, 0.0, 1e-9);
    CHECK_NEAR(m.hold_tilt_min_deg, 10.0, 1e-6);
    CHECK_NEAR(m.hold_tilt_max_deg, 10.0, 1e-6);
    CHECK_NEAR(m.burnout_tilt_deg, 10.0, 0.05);
    CHECK_NEAR(m.burnout_dir_err_deg, 0.0, 1e-6);
    CHECK_NEAR(m.return_t_s, 1.2, TOL_S); /* 10 deg to below 2 deg over 0.8 of 1.5 s */
    CHECK_NEAR(m.window_end_t_s, 6.0, TOL_S);
    CHECK_NEAR(m.window_end_tilt_deg, 0.0, 1e-9);
    CHECK_NEAR(m.max_roll_rate_dps, 5.0, 1e-9);
    CHECK_NEAR(m.saturation_frac, 0.5 / 5.0, 2.0 * DT_S / 5.0);
    CHECK_NEAR(m.max_mach, 0.3, 1e-12);
    CHECK(m.nonfinite_ticks == 0);
    CHECK(criteria_nominal(&m, stderr));
}

static void test_no_return_leaves_return_time_unknown(void)
{
    run_metrics_t m;
    fly_profile(&m, 10.0, 7.0); /* still above 2 deg at 6 s */
    CHECK(isnan(m.return_t_s));
    CHECK_NEAR(m.window_end_t_s, 6.0, TOL_S);
}

static void test_window_ends_at_apogee_without_a_qbar_drop(void)
{
    run_metrics_t m;
    start(&m);
    for (int i = 0; i * DT_S < 8.0; i++) {
        const double t = i * DT_S;
        tick_t k       = profile_tick(t, 1.5);
        k.qbar_pa      = 20000.0;
        if (t >= 7.0) k.vel_up_mps = -1.0;
        feed(&m, t, &k);
    }
    CHECK_NEAR(m.window_end_t_s, 7.0, TOL_S);
}

static void test_direction_error_is_signed_azimuth(void)
{
    run_metrics_t m;
    start(&m);
    tick_t k = {
        .tilt_deg = 10.0, .lean_az_deg = AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG + 30.0, .qbar_pa = 20000.0};
    feed(&m, BURNOUT_S, &k);
    CHECK_NEAR(m.burnout_dir_err_deg, 30.0, 1e-6);
}

static void test_direction_follows_pad_roll(void)
{
    run_metrics_t m;
    metrics_init(&m, BURNOUT_S);
    const double z[3] = {0.0, 0.0, 1.0};
    plant_t pad       = {.q = dquat_from_axis_angle(z, 90.0 * SIM_DEG2RAD), .on_rail = true};
    metrics_ignite(&m, &pad, true, 0.0);
    tick_t k = {
        .tilt_deg = 10.0, .lean_az_deg = AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG + 90.0, .qbar_pa = 20000.0};
    feed(&m, BURNOUT_S, &k);
    CHECK_NEAR(m.burnout_dir_err_deg, 0.0, 1e-6);
}

static void test_pre_tilt_includes_the_tilt_entry_only_after_arm_plus_quarter_second(void)
{
    run_metrics_t m;
    start(&m);
    feed(&m, ARM_S,
         &(tick_t){
             .armed = true, .phase = ATT_CTRL_VERTICAL, .tilt_deg = 5.0, .qbar_pa = 1e4, .vel_up_mps = 50.0});
    CHECK(isnan(m.pre_tilt_max_deg));
    feed(&m, ARM_S + 0.25,
         &(tick_t){
             .armed = true, .phase = ATT_CTRL_TILT, .tilt_deg = 1.5, .qbar_pa = 1e4, .vel_up_mps = 50.0});
    CHECK_NEAR(m.pre_tilt_max_deg, 1.5, 1e-9);
    feed(&m, ARM_S + 0.3,
         &(tick_t){
             .armed = true, .phase = ATT_CTRL_TILT, .tilt_deg = 4.0, .qbar_pa = 1e4, .vel_up_mps = 50.0});
    CHECK_NEAR(m.pre_tilt_max_deg, 1.5, 1e-9);
}

static void test_nonfinite_counted_on_the_pad(void)
{
    run_metrics_t m;
    metrics_init(&m, BURNOUT_S);
    const plant_t pad = plant_at(0.0, &(tick_t){0});
    flight_core_t core;
    memset(&core, 0, sizeof core);
    flight_core_output_t out;
    memset(&out, 0, sizeof out);
    metrics_tick(&m, &pad, &core, &out, false);
    CHECK(m.nonfinite_ticks == 1);
    CHECK(isnan(m.max_mach));
}

/* True when criteria_nominal fails m and its report contains want. */
static bool nominal_fails_with(const run_metrics_t *m, const char *want)
{
    FILE *sink = tmpfile();
    CHECK(sink != NULL);
    if (!sink) return false;
    const bool ok = criteria_nominal(m, sink);
    char text[1024];
    rewind(sink);
    const size_t n = fread(text, 1, sizeof text - 1, sink);
    text[n]        = '\0';
    fclose(sink);
    if (!ok && strstr(text, want)) return true;
    if (test_fail_())
        fprintf(stderr, "expected a failure naming '%s', got %s: %s", want, ok ? "pass" : "fail", text);
    return false;
}

static void test_nominal_criteria_report_each_failure(void)
{
    run_metrics_t good;
    fly_profile(&good, 1.5, 7.0);
    const char *const want[] = {
        "hold_tilt_max_deg",   "return_t_s not measured", "max_roll_rate_dps", "saturation_frac",
        "burnout_dir_err_deg", "profile: phases",         "max_mach",
    };
    for (size_t k = 0; k < sizeof want / sizeof want[0]; k++) {
        run_metrics_t m = good;
        switch (k) {
            case 0:  m.hold_tilt_max_deg += 3.0; break;
            case 1:  m.return_t_s = NAN; break;
            case 2:  m.max_roll_rate_dps = 31.0; break;
            case 3:  m.saturation_frac = 0.21; break;
            case 4:  m.burnout_dir_err_deg = -5.5; break;
            case 5:  strcpy(m.phases, "VERTICAL,TILT,HOLD,RETURN,ABORT"); break;
            default: m.max_mach = 0.81; break;
        }
        (void)nominal_fails_with(&m, want[k]);
    }
}

/* Value of "pass_<key>" written by criteria_dispersed for m; -1 when absent. */
static int dispersed_pass(const run_metrics_t *m, const char *key)
{
    FILE *out = tmpfile(), *sink = tmpfile();
    CHECK(out != NULL && sink != NULL);
    if (!out || !sink) return -1;
    (void)criteria_dispersed(m, out, sink);
    rewind(out);
    char k[64];
    int v, found = -1;
    while (fscanf(out, "pass_%63s %d\n", k, &v) == 2)
        if (strcmp(k, key) == 0) found = v;
    fclose(out);
    fclose(sink);
    return found;
}

static void test_dispersed_criteria(void)
{
    run_metrics_t good;
    fly_profile(&good, 1.5, 7.0);
    good.gyro_bias_residual_dps     = 0.01;
    static const char *const KEYS[] = {"run_completed", "burnout",    "window_end_below_burnout",
                                       "window_end",    "saturation", "gyro_bias"};
    for (size_t i = 0; i < sizeof KEYS / sizeof KEYS[0]; i++) CHECK(dispersed_pass(&good, KEYS[i]) == 1);

    run_metrics_t m    = good;
    m.burnout_tilt_deg = 13.5;
    CHECK(dispersed_pass(&m, "burnout") == 0);
    CHECK(dispersed_pass(&m, "window_end") == 1);
    m                     = good;
    m.burnout_dir_err_deg = 10.5;
    CHECK(dispersed_pass(&m, "burnout") == 0);
    m                     = good;
    m.window_end_tilt_deg = 5.5;
    CHECK(dispersed_pass(&m, "window_end") == 0);
    CHECK(dispersed_pass(&m, "window_end_below_burnout") == 1);
    m.window_end_tilt_deg = 10.5;
    CHECK(dispersed_pass(&m, "window_end_below_burnout") == 0);
    m                 = good;
    m.saturation_frac = 0.25;
    CHECK(dispersed_pass(&m, "saturation") == 0);
    m                        = good;
    m.gyro_bias_residual_dps = 0.06;
    CHECK(dispersed_pass(&m, "gyro_bias") == 0);
    CHECK(dispersed_pass(&m, "run_completed") == 1);
    m           = good;
    m.pad_ready = false;
    CHECK(dispersed_pass(&m, "run_completed") == 0);
    CHECK(dispersed_pass(&m, "burnout") == 1);
}

int main(void)
{
    test_nominal_profile();
    test_no_return_leaves_return_time_unknown();
    test_window_ends_at_apogee_without_a_qbar_drop();
    test_direction_error_is_signed_azimuth();
    test_direction_follows_pad_roll();
    test_pre_tilt_includes_the_tilt_entry_only_after_arm_plus_quarter_second();
    test_nonfinite_counted_on_the_pad();
    test_nominal_criteria_report_each_failure();
    test_dispersed_criteria();
    return test_report("test_metrics");
}
