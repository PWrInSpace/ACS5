/* 6DOF rigid-body rocket plant from the launch rail to apogee; aerodynamics per docs/aero_format.md. */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "aero_file.h"
#include "sim_math.h"

typedef struct {
    const aero_model_t *aero;
    double rail_tilt_deg, rail_azimuth_deg;  /* rail axis tilted from up toward this world azimuth (from +x toward +y) */
    double pad_roll_deg;                      /* body +X azimuth when the rail is vertical */
    double wind_w[3];                         /* m/s, world */
    double thrust_misalign_deg, thrust_misalign_az_deg;  /* thrust axis off +Z_b, toward this body azimuth */
    double roll_trim_cl;                      /* standing roll moment coefficient (fin misalignment) */
    double k_int;                             /* tail roll moment = k_int * sum of canard roll moments */
    double canard_roll_pos_deg[4];            /* phi_i of canard i: body azimuth from +X toward +Y */
} plant_config_t;

/* Diagnostics of the last step, evaluated at its starting state with its deflections. */
typedef struct {
    double mach, qbar_pa, airspeed_mps, alpha_rad, thrust_n, mass_kg;
    double specific_force_b[3]; /* (total force - gravity)/m, body: what an accelerometer reads */
    double moment_b[3];         /* about the CG, body; rail reaction excluded */
} plant_diag_t;

typedef struct {
    double t_s;                 /* since ignition */
    double pos_w[3], vel_w[3];  /* CG; pos 0 at ignition */
    dquat_t q;                  /* body -> world */
    double w_b[3];
    bool on_rail;
    plant_diag_t diag;
} plant_t;

/* At rest on the rail at t = 0, attitude from rail tilt/azimuth and pad roll. Diagnostics of the vehicle
   held before ignition: specific force g0 up, mass at t = 0, thrust, airspeed and moment zero. */
void plant_init(plant_t *p, const plant_config_t *cfg);

/* Advances *p by h_s with one RK4 step, canard i held at delta_rad[i]; thrust acts at the nozzle, on the
   body axis at length_m. False, with *p unchanged and the reason in err, on Mach above the aero table,
   altitude outside ISA or a non-finite state. */
bool plant_step(plant_t *p, const plant_config_t *cfg, const double delta_rad[4], double h_s,
                char *err, size_t err_len);
