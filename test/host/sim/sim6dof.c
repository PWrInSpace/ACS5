// 6DOF flight simulator on the .aero plant.
//   Open loop, canards held at zero from ignition to apogee:
//     sim6dof --aero <file> --open-loop [--dispersion <file>] [--csv <file>]
//   Closed loop, flight_tick on the sensor and servo models from a pad phase through ignition to apogee:
//     sim6dof --aero <file> --closed-loop [--seed N] [--check-smoke | --check-nominal | --check-dispersed]
//             [--dispersion <file>] [--csv <file>]
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aero_file.h"
#include "config/airframe.h"
#include "criteria.h"
#include "dispersion.h"
#include "flight/flight_core.h"
#include "gust.h"
#include "metrics.h"
#include "plant.h"
#include "sensors.h"
#include "servo_model.h"
#include "sim_math.h"
#include "utils/control_rate.h"

#define SUBSTEPS                4 /* RK4 plant steps per control tick */
#define MAX_FLIGHT_S            300.0
#define PAD_S                   30.0 /* closed loop: still on the rail before ignition */
#define APOGEE_TAIL_S           1.0  /* closed loop: flown past apogee unless FALLING comes first */
#define SERVO_TAU_S             0.03
#define GUST_SEED_SALT          0x6A09E667u /* gusts draw from their own stream, independent of sensor noise */
#define SMOKE_MAX_ROLL_RATE_DPS 90.0

/* Exit codes; EXIT_INPUT: usage, .aero or dispersion load, or CSV file error. */
enum
{
    EXIT_INPUT = 1,
    EXIT_PLANT = 2,
    EXIT_CHECK = 3
};

static const double ZERO_DELTA[4] = {0.0};

typedef enum
{
    MODE_NONE,
    MODE_OPEN_LOOP,
    MODE_CLOSED_LOOP
} sim_mode_t;

typedef enum
{
    CHECK_NONE,
    CHECK_SMOKE,
    CHECK_NOMINAL,
    CHECK_DISPERSED
} check_t;

static const struct
{
    const char *flag, *name;
} CHECKS[] = {{NULL, NULL},
              {"--check-smoke", "smoke"},
              {"--check-nominal", "nominal"},
              {"--check-dispersed", "dispersed"}};

typedef struct
{
    const char *aero_path, *csv_path;
    sim_mode_t mode;
    check_t check;
    bool seed_given, help;
    uint32_t seed;
    const char *dispersion_path;
} options_t;

typedef struct
{
    double rail_exit_t_s, burnout_speed_mps, burnout_air_angle_deg, burnout_air_azimuth_deg, apogee_m,
        apogee_t_s;
} result_t;

typedef struct
{
    run_metrics_t metrics;
    double apogee_m;
} closed_result_t;

static aero_model_t model;

static const char USAGE[] = "usage: sim6dof --aero <file> --open-loop [--dispersion <file>] [--csv <file>]\n"
                            "       sim6dof --aero <file> --closed-loop [--seed N] [--check-smoke | "
                            "--check-nominal | --check-dispersed] "
                            "[--dispersion <file>]\n"
                            "               [--csv <file>]\n";

static const char HELP[] =
    "\n"
    "  --aero <file>        .aero model written by acs5-aero build\n"
    "  --open-loop          canards held at zero from ignition to apogee\n"
    "  --closed-loop        flight_tick on the sensor and servo models, 30 s pad phase first\n"
    "  --dispersion <file>  departures from the nominal run (docs/dispersion_format.md), default none\n"
    "  --seed N             closed loop: sensor noise seed, default 1\n"
    "  --check-smoke        closed loop: exit 3 unless the smoke conditions hold (docs/design.md)\n"
    "  --check-nominal      closed loop: exit 3 unless the nominal acceptance criteria hold "
    "(docs/design.md)\n"
    "  --check-dispersed    closed loop: print pass_<criterion> 0|1 for the per-run Monte Carlo criteria, "
    "exit 3 unless all hold\n"
    "  --csv <file>         per-tick trace\n"
    "\n"
    "Prints one \"key value\" result per line. Exit codes: 0 ok, 1 input error, 2 plant error, 3 check "
    "failed.\n";

/* Reports an option error with the usage on stderr; returns EXIT_INPUT. */
static int usage_error(const char *fmt, const char *arg)
{
    fputs("sim6dof: ", stderr);
    fprintf(stderr, fmt, arg);
    fputc('\n', stderr);
    fputs(USAGE, stderr);
    return EXIT_INPUT;
}

/* True when text is a whole unsigned decimal that fits in 32 bits, stored in *out. */
static bool parse_u32(const char *text, uint32_t *out)
{
    char *end;
    if (text[0] < '0' || text[0] > '9') return false;
    const unsigned long long v = strtoull(text, &end, 10);
    if (*end != '\0' || v > UINT32_MAX) return false;
    *out = (uint32_t)v;
    return true;
}

/* 0 when *o is complete or help was asked for; otherwise EXIT_INPUT, reported on stderr. */
static int parse_options(int argc, char **argv, options_t *o)
{
    *o = (options_t){.seed = sensors_config_default().seed};
    for (int i = 1; i < argc; i++) {
        const char *key = argv[i];
        if (strcmp(key, "--help") == 0 || strcmp(key, "-h") == 0) {
            o->help = true;
            return 0;
        }
        const bool open = strcmp(key, "--open-loop") == 0;
        if (open || strcmp(key, "--closed-loop") == 0) {
            if (o->mode != MODE_NONE)
                return usage_error("%s: give only one of --open-loop, --closed-loop", key);
            o->mode = open ? MODE_OPEN_LOOP : MODE_CLOSED_LOOP;
            continue;
        }
        check_t check = CHECK_NONE;
        for (check_t c = CHECK_SMOKE; c <= CHECK_DISPERSED; c++)
            if (strcmp(key, CHECKS[c].flag) == 0) check = c;
        if (check != CHECK_NONE) {
            if (o->check != CHECK_NONE) return usage_error("%s: give only one --check-* option", key);
            o->check = check;
            continue;
        }
        if (i + 1 >= argc) return usage_error("%s: unknown option or missing value", key);
        const char *value = argv[++i];
        if (strcmp(key, "--aero") == 0)
            o->aero_path = value;
        else if (strcmp(key, "--csv") == 0)
            o->csv_path = value;
        else if (strcmp(key, "--seed") == 0) {
            if (!parse_u32(value, &o->seed))
                return usage_error("--seed: %s is not an unsigned 32-bit integer", value);
            o->seed_given = true;
        } else if (strcmp(key, "--dispersion") == 0) {
            o->dispersion_path = value;
        } else
            return usage_error("%s: unknown option", key);
    }
    if (o->mode == MODE_OPEN_LOOP && (o->check != CHECK_NONE || o->seed_given))
        return usage_error("%s", "--seed and --check-* need --closed-loop");
    if (o->mode == MODE_NONE) return usage_error("%s", "give one of --open-loop, --closed-loop");
    if (o->aero_path == NULL) return usage_error("%s", "--aero <file> is required");
    return 0;
}

static void csv_header(FILE *f, bool closed_loop)
{
    fputs("t_s,pos_x_m,pos_y_m,pos_z_m,vel_x_mps,vel_y_mps,vel_z_mps,q_w,q_x,q_y,q_z,"
          "w_x_rads,w_y_rads,w_z_rads,mach,qbar_pa,alpha_rad,"
          "delta_0_rad,delta_1_rad,delta_2_rad,delta_3_rad",
          f);
    if (closed_loop)
        fputs(",cmd_0_rad,cmd_1_rad,cmd_2_rad,cmd_3_rad,flight_state,ctrl_arm,ctrl_phase,"
              "est_q_w,est_q_x,est_q_y,est_q_z",
              f);
    fputc('\n', f);
}

/* The common columns of one row, no line end: the state s at t, and the diagnostics d evaluated at
   that state with delta. */
static void csv_row(FILE *f, double t, const plant_t *s, const plant_diag_t *d, const double delta[4])
{
    fprintf(f,
            "%.3f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
            "%.9g,%.9g,%.9g,%.9g",
            t, s->pos_w[0], s->pos_w[1], s->pos_w[2], s->vel_w[0], s->vel_w[1], s->vel_w[2], s->q.w, s->q.x,
            s->q.y, s->q.z, s->w_b[0], s->w_b[1], s->w_b[2], d->mach, d->qbar_pa, d->alpha_rad, delta[0],
            delta[1], delta[2], delta[3]);
}

/* The closed-loop columns of one row and its line end. */
static void csv_closed_loop_cols(FILE *f, const flight_core_t *c, const flight_core_output_t *out)
{
    fprintf(f, ",%.9g,%.9g,%.9g,%.9g,%d,%d,%d,%.9g,%.9g,%.9g,%.9g\n", out->fin_cmd_rad[0],
            out->fin_cmd_rad[1], out->fin_cmd_rad[2], out->fin_cmd_rad[3], (int)c->sm.state,
            (int)c->arm.state, (int)c->ctrl.phase, c->est.q.w, c->est.q.x, c->est.q.y, c->est.q.z);
}

/* Rail exit and apogee of a flight, NAN until reached. */
typedef struct
{
    double rail_exit_t_s, apogee_m, apogee_t_s;
} events_t;

/* Records the events reached by the state p at its time; true once past apogee. */
static bool track_events(events_t *ev, const plant_t *p)
{
    if (!p->on_rail && isnan(ev->rail_exit_t_s)) ev->rail_exit_t_s = p->t_s;
    if (!isnan(ev->rail_exit_t_s) && isnan(ev->apogee_m) && p->vel_w[2] <= 0.0) {
        ev->apogee_m   = p->pos_w[2];
        ev->apogee_t_s = p->t_s;
    }
    return !isnan(ev->apogee_m);
}

/* One control tick of SUBSTEPS plant steps, canards from servo (stepped along) or at zero without one,
   each substep recorded into the IMU delay line of sensors when given; writes the CSV row of the tick's
   start state, no line end. False with the reason in err on a plant failure. */
static bool plant_tick(plant_t *p, const plant_config_t *cfg, servo_model_t *servo, sensors_t *sensors,
                       FILE *csv, char *err, size_t err_len)
{
    const double h_s = CONTROL_TICK_MS / 1000.0 / SUBSTEPS;
    if (p->t_s >= MAX_FLIGHT_S) {
        snprintf(err, err_len, "no apogee within %.0f s", MAX_FLIGHT_S);
        return false;
    }
    const plant_t start = *p;
    for (int k = 0; k < SUBSTEPS; k++) {
        if (servo) servo_model_step(servo, h_s);
        const double *delta = servo ? servo->pos : ZERO_DELTA;
        if (!plant_step(p, cfg, delta, h_s, err, err_len)) return false;
        if (sensors) sensors_record_imu(sensors, p);
        if (k == 0 && csv) csv_row(csv, start.t_s, &start, &p->diag, delta);
    }
    return true;
}

/* Flies from ignition to apogee with the canards at zero; false with the reason in err on a plant failure. */
static bool fly_open_loop(const plant_config_t *cfg, FILE *csv, result_t *r, char *err, size_t err_len)
{
    const double burnout_t_s = cfg->aero->mass[cfg->aero->n_mass - 1].t_s;
    plant_t p;
    plant_init(&p, cfg);
    events_t ev = {NAN, NAN, NAN};
    *r = (result_t){.burnout_speed_mps = NAN, .burnout_air_angle_deg = NAN, .burnout_air_azimuth_deg = NAN};
    if (csv) csv_header(csv, false);
    while (!track_events(&ev, &p)) {
        if (p.t_s >= burnout_t_s && isnan(r->burnout_speed_mps)) {
            double v_air[3];
            for (int i = 0; i < 3; i++) v_air[i] = p.vel_w[i] - cfg->wind_w[i];
            r->burnout_speed_mps       = dvec3_norm(v_air);
            r->burnout_air_angle_deg   = atan2(hypot(v_air[0], v_air[1]), v_air[2]) / SIM_DEG2RAD;
            r->burnout_air_azimuth_deg = atan2(v_air[1], v_air[0]) / SIM_DEG2RAD;
        }
        if (!plant_tick(&p, cfg, NULL, NULL, csv, err, err_len)) return false;
        if (csv) fputc('\n', csv);
    }
    r->rail_exit_t_s = ev.rail_exit_t_s;
    r->apogee_m      = ev.apogee_m;
    r->apogee_t_s    = ev.apogee_t_s;
    return true;
}

static bool all_finite(const float *v, size_t n)
{
    for (size_t i = 0; i < n; i++)
        if (!isfinite(v[i])) return false;
    return true;
}

/* Sensor inputs, estimator, controller and canard commands of one tick all finite. */
static bool tick_finite(const flight_core_input_t *in, const flight_core_t *c,
                        const flight_core_output_t *out)
{
    const float q[4]       = {c->est.q.w, c->est.q.x, c->est.q.y, c->est.q.z};
    const float scalars[5] = {in->baro_pressure_pa, in->baro_temp_c, in->baro_dt_s, c->qbar_pa,
                              c->baro_alt_m};
    return all_finite(in->accel_mps2, 3) && all_finite(in->gyro_rads, 3) && all_finite(in->mag_ut, 3) &&
           all_finite(scalars, 5) && all_finite(q, 4) && all_finite(c->est.vel, 3) &&
           all_finite(c->est.pos, 3) && all_finite(c->est.ang_vel, 3) && all_finite(c->ctrl.sp.s, 2) &&
           all_finite(c->ctrl.rate_sp, 3) && all_finite(c->ctrl.integ, 3) && all_finite(out->fin_cmd_rad, 4);
}

/* Pad phase, ignition, then flight_tick every control tick on the sensor models, servos and plant every
   RK4 substep, until FALLING or APOGEE_TAIL_S after apogee; false with the reason in err on a plant failure. */
static bool fly_closed_loop(const plant_config_t *nominal_cfg, const dispersion_t *disp, uint32_t seed,
                            FILE *csv, closed_result_t *r, char *err, size_t err_len)
{
    plant_config_t cfg       = *nominal_cfg;
    const aero_model_t *m    = cfg.aero;
    const uint32_t pad_ticks = SEC_TO_TICKS(PAD_S);
    const double tick_s      = CONTROL_TICK_MS / 1000.0;
    double steady_wind_w[3];
    memcpy(steady_wind_w, cfg.wind_w, sizeof steady_wind_w);
    gust_t gust;
    gust_init(&gust, disp->gust_intensity_mps, disp->wind_from_deg, seed ^ GUST_SEED_SALT);

    sensors_config_t sensors_cfg = sensors_config_default();
    sensors_cfg.seed             = seed;
    dispersion_apply_sensors(disp, pad_ticks, tick_s / SUBSTEPS, &sensors_cfg);
    sensors_t sensors;
    sensors_init(&sensors, &sensors_cfg);
    servo_model_t servo;
    servo_model_init(&servo, SERVO_TAU_S);
    flight_core_t core;
    flight_core_init(&core);
    plant_t p;
    plant_init(&p, &cfg);

    r->apogee_m = NAN;
    metrics_init(&r->metrics, m->mass[m->n_mass - 1].t_s);
    events_t ev = {NAN, NAN, NAN};
    if (csv) csv_header(csv, true);

    for (uint32_t k = 0;; k++) {
        const bool ignited = k >= pad_ticks;
        if (k == pad_ticks) {
            double residual_dps = 0.0;
            for (int i = 0; i < 3; i++)
                residual_dps =
                    fmax(residual_dps,
                         fabs(sensors_cfg.gyro_bias_rads[i] - (double)core.est.gyro_bias[i]) / SIM_DEG2RAD);
            metrics_ignite(&r->metrics, &p, core.est.calib.done && core.est.q_valid && core.datum.set,
                           residual_dps);
        }
        if (ignited) {
            track_events(&ev, &p);
            if (core.sm.state == FLIGHT_STATE_FALLING || p.t_s >= ev.apogee_t_s + APOGEE_TAIL_S) {
                r->apogee_m = ev.apogee_m;
                return true;
            }
        }

        flight_core_input_t in;
        sensors_sample(&sensors, &p, m->site_altitude_m, k, &in);
        flight_core_output_t out;
        flight_tick(&core, &in, &out);
        metrics_tick(&r->metrics, &p, &core, &out, tick_finite(&in, &core, &out));

        servo_model_command(&servo, out.fin_cmd_rad, CONTROL_TICK_MS);
        if (!ignited) continue;
        if (disp->gust_intensity_mps > 0.0) {
            gust_step(&gust, tick_s, p.pos_w[2], p.diag.airspeed_mps);
            double g[3];
            gust_velocity_w(&gust, g);
            for (int i = 0; i < 3; i++) cfg.wind_w[i] = steady_wind_w[i] + g[i];
        }
        if (!plant_tick(&p, &cfg, &servo, &sensors, csv, err, err_len)) return false;
        if (csv) csv_closed_loop_cols(csv, &core, &out);
    }
}

/* Prints each failed smoke condition to stderr; true when all hold. */
static bool check_smoke(const closed_result_t *r)
{
    const run_metrics_t *m = &r->metrics;
    bool ok                = true;
    if (!m->pad_ready) {
        fputs("sim6dof: smoke: calibration or baro datum not complete at ignition\n", stderr);
        ok = false;
    }
    if (!(m->arm_t_s >= 0.9 && m->arm_t_s <= 1.3)) {
        fprintf(stderr, "sim6dof: smoke: arm_t_s %.3f outside [0.9, 1.3]\n", m->arm_t_s);
        ok = false;
    }
    if (strcmp(m->phases, "VERTICAL,TILT,HOLD,RETURN") != 0) {
        fprintf(stderr, "sim6dof: smoke: phases %s, expected VERTICAL,TILT,HOLD,RETURN\n", m->phases);
        ok = false;
    }
    if (!(m->burnout_tilt_deg > 3.0)) {
        fprintf(stderr, "sim6dof: smoke: burnout_tilt_deg %.3f not above 3\n", m->burnout_tilt_deg);
        ok = false;
    }
    if (!(m->window_end_tilt_deg < 0.5 * m->burnout_tilt_deg)) {
        fprintf(stderr, "sim6dof: smoke: window_end_tilt_deg %.3f not below half of burnout_tilt_deg\n",
                m->window_end_tilt_deg);
        ok = false;
    }
    if (!(fabs(m->burnout_dir_err_deg) < 45.0)) {
        fprintf(stderr, "sim6dof: smoke: |burnout_dir_err_deg| %.3f not below 45\n", m->burnout_dir_err_deg);
        ok = false;
    }
    if (!(m->max_roll_rate_dps < SMOKE_MAX_ROLL_RATE_DPS)) {
        fprintf(stderr, "sim6dof: smoke: max_roll_rate_dps %.1f not below %.0f\n", m->max_roll_rate_dps,
                SMOKE_MAX_ROLL_RATE_DPS);
        ok = false;
    }
    if (m->nonfinite_ticks > 0) {
        fprintf(stderr, "sim6dof: smoke: non-finite values (%lu ticks)\n", m->nonfinite_ticks);
        ok = false;
    }
    if (isnan(m->window_end_tilt_deg) || isnan(r->apogee_m)) {
        fputs("sim6dof: smoke: window end or apogee not reached\n", stderr);
        ok = false;
    }
    return ok;
}

/* Closes csv, if open; false, reported on stderr, when a write failed. */
static bool close_csv(FILE *csv, const char *path)
{
    if (!csv) return true;
    bool ok = !ferror(csv);
    ok      = fclose(csv) == 0 && ok;
    if (!ok) fprintf(stderr, "sim6dof: %s: write failed\n", path);
    return ok;
}

int main(int argc, char **argv)
{
    options_t o;
    const int parse_status = parse_options(argc, argv, &o);
    if (parse_status != 0) return parse_status;
    if (o.help) {
        printf("%s%s", USAGE, HELP);
        return 0;
    }
    char err[256];
    if (!aero_load(o.aero_path, &model, err, sizeof err)) {
        fprintf(stderr, "sim6dof: %s: %s\n", o.aero_path, err);
        return EXIT_INPUT;
    }
    if (o.mode == MODE_CLOSED_LOOP &&
        model.canard_max_deflection_deg != (double)AIRFRAME_MAX_DEFLECTION_DEG) {
        fprintf(stderr,
                "sim6dof: %s: canard_max_deflection_deg %g differs from the firmware's "
                "AIRFRAME_MAX_DEFLECTION_DEG %g\n",
                o.aero_path, model.canard_max_deflection_deg, (double)AIRFRAME_MAX_DEFLECTION_DEG);
        return EXIT_INPUT;
    }
    dispersion_t disp = dispersion_nominal();
    if (o.dispersion_path && !dispersion_load(o.dispersion_path, &disp, err, sizeof err)) {
        fprintf(stderr, "sim6dof: %s: %s\n", o.dispersion_path, err);
        return EXIT_INPUT;
    }
    dispersion_apply_model(&disp, &model);
    plant_config_t cfg = {.aero = &model, .canard_roll_pos_deg = AIRFRAME_CANARD_ROLL_POS_DEG};
    dispersion_apply_plant(&disp, &cfg);

    FILE *csv = NULL;
    if (o.csv_path && !(csv = fopen(o.csv_path, "w"))) {
        fprintf(stderr, "sim6dof: %s: %s\n", o.csv_path, strerror(errno));
        return EXIT_INPUT;
    }

    if (o.mode == MODE_OPEN_LOOP) {
        result_t r;
        const bool flown  = fly_open_loop(&cfg, csv, &r, err, sizeof err);
        const bool csv_ok = close_csv(csv, o.csv_path);
        if (!flown) {
            fprintf(stderr, "sim6dof: %s\n", err);
            return EXIT_PLANT;
        }
        if (!csv_ok) return EXIT_INPUT;
        printf("rail_exit_t_s %.6f\n", r.rail_exit_t_s);
        printf("burnout_speed_mps %.6f\n", r.burnout_speed_mps);
        printf("burnout_air_angle_deg %.6f\n", r.burnout_air_angle_deg);
        printf("burnout_air_azimuth_deg %.6f\n", r.burnout_air_azimuth_deg);
        printf("apogee_m %.6f\n", r.apogee_m);
        printf("apogee_t_s %.6f\n", r.apogee_t_s);
        return 0;
    }

    closed_result_t r;
    const bool flown  = fly_closed_loop(&cfg, &disp, o.seed, csv, &r, err, sizeof err);
    const bool csv_ok = close_csv(csv, o.csv_path);
    if (!flown) {
        fprintf(stderr, "sim6dof: %s\n", err);
        return EXIT_PLANT;
    }
    if (!csv_ok) return EXIT_INPUT;
    metrics_print(stdout, &r.metrics);
    printf("apogee_m %.6f\n", r.apogee_m);
    if (r.metrics.nonfinite_ticks > 0)
        fprintf(stderr, "sim6dof: %lu ticks with a non-finite flight-software value\n",
                r.metrics.nonfinite_ticks);
    bool ok = true;
    switch (o.check) {
        case CHECK_NONE:      break;
        case CHECK_SMOKE:     ok = check_smoke(&r); break;
        case CHECK_NOMINAL:   ok = criteria_nominal(&r.metrics, stderr); break;
        case CHECK_DISPERSED: ok = criteria_dispersed(&r.metrics, stdout, stderr); break;
    }
    if (o.check != CHECK_NONE && ok) fprintf(stderr, "sim6dof: %s: OK\n", CHECKS[o.check].name);
    return ok ? 0 : EXIT_CHECK;
}
