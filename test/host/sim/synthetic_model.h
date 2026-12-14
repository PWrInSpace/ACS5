/* Synthetic aero model shared by the plant tests. */
#pragma once

#include <stdio.h>
#include <string.h>

#include "aero_file.h"
#include "config/airframe.h"
#include "plant.h"
#include "sim_math.h"

/* Constant coefficients up to Mach 0.8, 2 s burn, canards ahead of the CG; vertical rail, no wind,
   X-layout canards from airframe.h. */
static inline void synthetic_model(aero_model_t *m, plant_config_t *cfg)
{
    memset(m, 0, sizeof *m);
    snprintf(m->name, sizeof m->name, "synthetic");
    m->ref_diameter_m            = 0.1;
    m->ref_area_m2               = SIM_PI * 0.1 * 0.1 / 4.0;
    m->length_m                  = 1.7;
    m->rail_length_m             = 3.0;
    m->site_altitude_m           = 100.0;
    m->canard_max_deflection_deg = 30.0;
    m->canard_stall_deg          = 15.0;
    m->canard_x_cp_m             = 0.5;
    m->canard_mac_radius_m       = 0.07;
    m->n_aero                    = 2;
    m->aero[0]                   = (aero_row_t){
                          .mach                = 0.0,
                          .nose_cna            = 2.0,
                          .nose_x_cp_m         = 0.2,
                          .tail_cna            = 17.0,
                          .tail_x_cp_m         = 1.6,
                          .canard_fin_cna      = 1.2,
                          .tail_clp            = -50.0,
                          .canard_clp          = -2.6,
                          .canard_roll_forcing = 0.84,
                          .tail_roll_forcing   = 5.0,
                          .cd_off              = 0.5,
                          .cd_on               = 0.46,
    };
    m->aero[1]      = m->aero[0];
    m->aero[1].mach = 0.8;
    m->n_mass       = 2;
    m->mass[0]      = (mass_row_t){
             .t_s = 0.0, .thrust_n = 200.0, .mass_kg = 5.0, .x_cg_m = 1.1, .ixx_kgm2 = 0.012, .iyy_kgm2 = 1.3};
    m->mass[1] = (mass_row_t){
        .t_s = 2.0, .thrust_n = 200.0, .mass_kg = 4.5, .x_cg_m = 1.05, .ixx_kgm2 = 0.011, .iyy_kgm2 = 1.2};

    *cfg = (plant_config_t){.aero = m, .canard_roll_pos_deg = AIRFRAME_CANARD_ROLL_POS_DEG};
}
