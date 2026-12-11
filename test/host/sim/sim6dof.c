// 6DOF flight simulator on the .aero plant. Open loop: canards held at zero from ignition to apogee.
//   sim6dof --aero <file> --open-loop [--rail-tilt-deg X] [--headwind-ms W] [--csv <file>]
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aero_file.h"
#include "plant.h"
#include "sim_math.h"
#include "utils/control_rate.h"

#define SUBSTEPS     4      /* RK4 plant steps per control tick */
#define MAX_FLIGHT_S 300.0

static const double CANARD_ROLL_POS_DEG[4] = {45.0, 135.0, 225.0, 315.0};
static const double ZERO_DELTA[4] = {0.0};

typedef struct {
    const char *aero_path, *csv_path;
    bool open_loop;
    double rail_tilt_deg, headwind_ms;
} options_t;

typedef struct {
    double rail_exit_t_s, burnout_speed_ms, burnout_air_angle_deg, apogee_m, apogee_t_s;
} result_t;

static aero_model_t model;

static int usage(void)
{
    fputs("usage: sim6dof --aero <file> --open-loop [--rail-tilt-deg X] [--headwind-ms W] [--csv <file>]\n",
          stderr);
    return 1;
}

/* True when text is a whole finite decimal number, stored in *out. */
static bool parse_real(const char *text, double *out)
{
    char *end;
    *out = strtod(text, &end);
    return end != text && *end == '\0' && isfinite(*out);
}

static bool parse_options(int argc, char **argv, options_t *o)
{
    *o = (options_t){0};
    for (int i = 1; i < argc; i++) {
        const char *key = argv[i];
        if (strcmp(key, "--open-loop") == 0) {
            o->open_loop = true;
            continue;
        }
        if (i + 1 >= argc)
            return false;
        const char *value = argv[++i];
        if (strcmp(key, "--aero") == 0)
            o->aero_path = value;
        else if (strcmp(key, "--csv") == 0)
            o->csv_path = value;
        else if (strcmp(key, "--rail-tilt-deg") == 0) {
            if (!parse_real(value, &o->rail_tilt_deg) || o->rail_tilt_deg < 0.0 || o->rail_tilt_deg >= 90.0)
                return false;
        } else if (strcmp(key, "--headwind-ms") == 0) {
            if (!parse_real(value, &o->headwind_ms))
                return false;
        } else
            return false;
    }
    return o->aero_path != NULL && o->open_loop;
}

static void csv_header(FILE *f)
{
    fputs("t_s,pos_x_m,pos_y_m,pos_z_m,vel_x_ms,vel_y_ms,vel_z_ms,q_w,q_x,q_y,q_z,"
          "w_x_rads,w_y_rads,w_z_rads,mach,qbar_pa,alpha_rad,"
          "delta_0_rad,delta_1_rad,delta_2_rad,delta_3_rad\n", f);
}

/* One row: the state s at t, and the diagnostics d evaluated at that state with delta. */
static void csv_row(FILE *f, double t, const plant_t *s, const plant_t *d, const double delta[4])
{
    fprintf(f, "%.3f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
               "%.9g,%.9g,%.9g,%.9g\n",
            t, s->pos_w[0], s->pos_w[1], s->pos_w[2], s->vel_w[0], s->vel_w[1], s->vel_w[2],
            s->q.w, s->q.x, s->q.y, s->q.z, s->w_b[0], s->w_b[1], s->w_b[2],
            d->mach, d->qbar_pa, d->alpha_rad, delta[0], delta[1], delta[2], delta[3]);
}

/* Flies from ignition to apogee with the canards at zero; false with the reason in err on a plant failure. */
static bool fly_open_loop(const plant_config_t *cfg, FILE *csv, result_t *r, char *err, size_t err_len)
{
    const double tick_s = CONTROL_TICK_MS / 1000.0, h_s = tick_s / SUBSTEPS;
    const double burnout_t_s = cfg->aero->mass[cfg->aero->n_mass - 1].t_s;
    plant_t p;
    plant_init(&p, cfg);
    *r = (result_t){NAN, NAN, NAN, NAN, NAN};
    if (csv)
        csv_header(csv);
    for (long n = 0;; n++) {
        const double t = (double)n * tick_s;
        if (!p.on_rail && isnan(r->rail_exit_t_s))
            r->rail_exit_t_s = t;
        if (t >= burnout_t_s && isnan(r->burnout_speed_ms)) {
            double v_air[3];
            for (int i = 0; i < 3; i++)
                v_air[i] = p.vel_w[i] - cfg->wind_w[i];
            r->burnout_speed_ms = dvec3_norm(v_air);
            r->burnout_air_angle_deg = atan2(hypot(v_air[0], v_air[1]), v_air[2]) / SIM_DEG2RAD;
        }
        if (!isnan(r->rail_exit_t_s) && p.vel_w[2] <= 0.0) {
            r->apogee_m = p.pos_w[2];
            r->apogee_t_s = t;
            return true;
        }
        if (t >= MAX_FLIGHT_S) {
            snprintf(err, err_len, "no apogee within %.0f s", MAX_FLIGHT_S);
            return false;
        }
        const plant_t start = p;
        for (int k = 0; k < SUBSTEPS; k++) {
            if (!plant_step(&p, cfg, ZERO_DELTA, h_s, err, err_len))
                return false;
            if (k == 0 && csv)
                csv_row(csv, t, &start, &p, ZERO_DELTA);
        }
    }
}

int main(int argc, char **argv)
{
    options_t o;
    if (!parse_options(argc, argv, &o))
        return usage();
    char err[256];
    if (!aero_load(o.aero_path, &model, err, sizeof err)) {
        fprintf(stderr, "sim6dof: %s: %s\n", o.aero_path, err);
        return 1;
    }
    plant_config_t cfg = {
        .aero = &model,
        .rail_tilt_deg = o.rail_tilt_deg,
        .rail_azimuth_deg = 0.0,
        /* The rail leans toward world +x; the headwind blows from there back over the pad. */
        .wind_w = {-o.headwind_ms, 0.0, 0.0},
    };
    memcpy(cfg.canard_roll_pos_deg, CANARD_ROLL_POS_DEG, sizeof CANARD_ROLL_POS_DEG);

    FILE *csv = NULL;
    if (o.csv_path && !(csv = fopen(o.csv_path, "w"))) {
        perror(o.csv_path);
        return 1;
    }
    result_t r;
    const bool flown = fly_open_loop(&cfg, csv, &r, err, sizeof err);
    bool csv_ok = true;
    if (csv) {
        csv_ok = !ferror(csv);
        csv_ok = fclose(csv) == 0 && csv_ok;
        if (!csv_ok)
            fprintf(stderr, "sim6dof: %s: write failed\n", o.csv_path);
    }
    if (!flown) {
        fprintf(stderr, "sim6dof: %s\n", err);
        return 2;
    }
    if (!csv_ok)
        return 1;
    printf("rail_exit_t_s %.6f\n", r.rail_exit_t_s);
    printf("burnout_speed_ms %.6f\n", r.burnout_speed_ms);
    printf("burnout_air_angle_deg %.6f\n", r.burnout_air_angle_deg);
    printf("apogee_m %.6f\n", r.apogee_m);
    printf("apogee_t_s %.6f\n", r.apogee_t_s);
    return 0;
}
