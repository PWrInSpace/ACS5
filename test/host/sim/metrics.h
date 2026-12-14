/* Per-run metrics of a closed-loop flight, measured on the plant's true attitude (docs/design.md#acceptance). */
#pragma once
#include <stdbool.h>
#include <stdio.h>

#include "flight/flight_core.h"
#include "plant.h"

typedef struct
{
    double arm_t_s;             /* t0: first armed tick, s since ignition */
    double pre_tilt_max_deg;    /* t0 + 0.25 s to the TILT entry tick, inclusive */
    double hold_tilt_min_deg;   /* t0 + 1.0 s to burnout */
    double hold_tilt_max_deg;   /* t0 + 1.0 s to burnout */
    double burnout_tilt_deg;    /* first tick at or after burnout */
    double burnout_dir_err_deg; /* lean azimuth at burnout from the commanded world direction, [-180, 180] */
    double return_t_s;          /* burnout to the tilt staying below 2 deg until the window end; NaN if not */
    double window_end_t_s;      /* first tick after burnout with plant qbar below the floor, or apogee */
    double window_end_tilt_deg;
    double max_roll_rate_dps;      /* plant |w_b[2]|, t0 + 1.0 s to the window end */
    double saturation_frac;        /* ticks t0 to the window end with a canard command at its limit */
    double max_mach;               /* ignition to the end of the run */
    char phases[128];              /* att_ctrl phases entered, IDLE left out, comma-separated */
    bool pad_ready;                /* gravity calibration, valid attitude and baro datum at ignition */
    double gyro_bias_residual_dps; /* largest axis error of the estimator gyro bias at ignition */
    unsigned long nonfinite_ticks; /* pad included */

    /* tracking state */
    double burnout_t_s, dir_w[2], last_above_t_s;
    unsigned long window_ticks, saturated_ticks;
    att_ctrl_phase_t phase;
    bool ignited, tilt_started, window_closed;
} run_metrics_t;

/* Every metric unknown (NaN), no phase entered; burnout_t_s is the end of the thrust table. */
void metrics_init(run_metrics_t *m, double burnout_t_s);

/* At ignition, plant p at rest on the rail: records pad readiness, the gyro bias residual and the commanded
   world direction, body azimuth AIRFRAME_MANEUVER_BODY_AZIMUTH_DEG made horizontal at the plant attitude. */
void metrics_ignite(run_metrics_t *m, const plant_t *p, bool pad_ready, double gyro_bias_residual_dps);

/* One control tick: plant state p at the tick start, core and out after flight_tick; finite tells
   whether every flight-software value of the tick was finite. Before ignition only finite counts. */
void metrics_tick(run_metrics_t *m, const plant_t *p, const flight_core_t *core,
                  const flight_core_output_t *out, bool finite);

/* Prints every metric as one "key value" line. */
void metrics_print(FILE *f, const run_metrics_t *m);
