/* .aero aerodynamic model file (docs/aero_format.md): parser and table interpolation. */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#define AERO_MAX_ROWS 256

typedef struct
{
    double mach, nose_cna, nose_x_cp_m, tail_cna, tail_x_cp_m, canard_fin_cna, tail_clp, canard_clp,
        canard_roll_forcing, tail_roll_forcing, cd_off, cd_on;
} aero_row_t;

typedef struct
{
    double t_s, thrust_n, mass_kg, x_cg_m, ixx_kgm2, iyy_kgm2;
} mass_row_t;

typedef struct
{
    char name[64];
    double ref_diameter_m, ref_area_m2, length_m, rail_length_m, site_altitude_m, canard_max_deflection_deg,
        canard_stall_deg, canard_x_cp_m, canard_mac_radius_m;
    size_t n_aero, n_mass;
    aero_row_t aero[AERO_MAX_ROWS];
    mass_row_t mass[AERO_MAX_ROWS];
} aero_model_t;

/* Parses .aero text into *m; on failure returns false, *m is unspecified and err holds "line N: <reason>". */
bool aero_parse(const char *text, aero_model_t *m, char *err, size_t err_len);

/* Reads the file at path and parses it as aero_parse does; a read failure is reported without a line number. */
bool aero_load(const char *path, aero_model_t *m, char *err, size_t err_len);

/* Aero row linearly interpolated at mach; false when mach < 0 or above the last row. */
bool aero_at_mach(const aero_model_t *m, double mach, aero_row_t *out);

/* Mass row at t_s since ignition, linear between rows; outside the table thrust is 0 and the
   mass properties are those of the nearest end row; a NaN t_s gives NaN mass properties. */
mass_row_t aero_mass_at(const aero_model_t *m, double t_s);
