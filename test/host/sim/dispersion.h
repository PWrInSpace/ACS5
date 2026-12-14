/* Dispersion file (docs/dispersion_format.md): one closed-loop run's departures from the nominal model. */
#pragma once
#include <stdbool.h>
#include <stddef.h>

#include "aero_file.h"
#include "plant.h"

typedef struct
{
    /* rocket */
    double inertia_scale, cd_scale, canard_eff_scale;
    double canard_stall_deg; /* NaN: the model's */
    double stability_shift_cal, impulse_scale, burn_time_scale, roll_interaction, tail_cant_deg;
    /* assembly */
    double thrust_misalign_deg, thrust_misalign_az_deg;
    /* launch */
    double rail_tilt_deg, rail_azimuth_deg, pad_roll_deg;
    double wind_mps, wind_from_deg;
} dispersion_t;

/* The nominal run: unit scales, zero offsets, the model's stall angle. */
dispersion_t dispersion_nominal(void);

/* Parses dispersion text into *d, keys absent from it nominal; false with "line N: <reason>" in err. */
bool dispersion_parse(const char *text, dispersion_t *d, char *err, size_t err_len);

/* Reads the file at path and parses it as dispersion_parse does. */
bool dispersion_load(const char *path, dispersion_t *d, char *err, size_t err_len);

/* Applies the rocket keys to the tables and scalars of *m. */
void dispersion_apply_model(const dispersion_t *d, aero_model_t *m);

/* Sets the launch, wind, assembly and roll-interaction fields of *cfg. */
void dispersion_apply_plant(const dispersion_t *d, plant_config_t *cfg);
