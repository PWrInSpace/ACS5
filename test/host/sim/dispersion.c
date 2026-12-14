#include "dispersion.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "kv_text.h"
#include "sim_math.h"
#include "utils/control_rate.h"

#define DISPERSION_FORMAT_VERSION 1
#define COUNT(a)                  (sizeof(a) / sizeof((a)[0]))

typedef struct
{
    const char *name;
    size_t offset;
    double lo, hi; /* accepted range */
    bool lo_open;  /* lo itself rejected */
} disp_key_t;

#define KEY(field, lo, hi, lo_open)                            \
    {                                                          \
        #field, offsetof(dispersion_t, field), lo, hi, lo_open \
    }

static const disp_key_t KEYS[] = {
    KEY(inertia_scale, 0.0, 10.0, true),
    KEY(cd_scale, 0.0, 10.0, true),
    KEY(canard_eff_scale, 0.0, 10.0, true),
    KEY(canard_stall_deg, 0.0, 90.0, true),
    KEY(stability_shift_cal, -10.0, 10.0, false),
    KEY(impulse_scale, 0.0, 10.0, true),
    KEY(burn_time_scale, 0.0, 10.0, true),
    KEY(roll_interaction, -10.0, 10.0, false),
    KEY(tail_cant_deg, -10.0, 10.0, false),
    KEY(thrust_misalign_deg, 0.0, 10.0, false),
    KEY(thrust_misalign_az_deg, -360.0, 360.0, false),
    KEY(rail_tilt_deg, 0.0, 89.0, false),
    KEY(rail_azimuth_deg, -360.0, 360.0, false),
    KEY(pad_roll_deg, -360.0, 360.0, false),
    KEY(wind_mps, 0.0, 50.0, false),
    KEY(wind_from_deg, -360.0, 360.0, false),
    KEY(gust_intensity_mps, 0.0, 20.0, false),
    KEY(gyro_bias_x_dps, -5.0, 5.0, false),
    KEY(gyro_bias_y_dps, -5.0, 5.0, false),
    KEY(gyro_bias_z_dps, -5.0, 5.0, false),
    KEY(accel_noise_scale, 0.0, 10.0, true),
    KEY(imu_delay_ms, 0.0, 4.0, false),
    KEY(baro_fail_t_s, 0.0, 1000.0, false),
};

dispersion_t dispersion_nominal(void)
{
    return (dispersion_t){
        .inertia_scale     = 1.0,
        .cd_scale          = 1.0,
        .canard_eff_scale  = 1.0,
        .canard_stall_deg  = NAN,
        .impulse_scale     = 1.0,
        .burn_time_scale   = 1.0,
        .accel_noise_scale = 1.0,
        .baro_fail_t_s     = INFINITY,
    };
}

static void set_value(dispersion_t *d, size_t offset, double v) { memcpy((char *)d + offset, &v, sizeof v); }

static bool parse(const char *text, size_t len, dispersion_t *d, char *err, size_t err_len)
{
    kv_reader_t r = kv_reader(text, len, err, err_len);
    kv_field_t f[2];
    bool seen[COUNT(KEYS)] = {false};
    *d                     = dispersion_nominal();

    if (!kv_check_text(&r) || !kv_next_fields(&r, f, 2, "'acs5_dispersion <version>'")) return false;
    if (!kv_field_is(f[0], "acs5_dispersion"))
        return kv_fail(&r, "not a dispersion file (starts with '%.*s')", KV_SHOWN(f[0]));
    size_t version;
    if (!kv_parse_count(f[1], DISPERSION_FORMAT_VERSION, &version) || version != DISPERSION_FORMAT_VERSION)
        return kv_fail(&r, "unsupported format version '%.*s', expected %d", KV_SHOWN(f[1]),
                       DISPERSION_FORMAT_VERSION);

    while (!kv_at_end(&r)) {
        if (!kv_next_fields(&r, f, 2, "'<key> <value>'")) return false;
        size_t k = 0;
        while (k < COUNT(KEYS) && !kv_field_is(f[0], KEYS[k].name)) k++;
        if (k == COUNT(KEYS)) return kv_fail(&r, "unknown key '%.*s'", KV_SHOWN(f[0]));
        if (seen[k]) return kv_fail(&r, "%s: given twice", KEYS[k].name);
        seen[k] = true;
        double v;
        const char *why = kv_parse_real(f[1], &v);
        if (why) return kv_fail(&r, "%s: '%.*s' %s", KEYS[k].name, KV_SHOWN(f[1]), why);
        if (v < KEYS[k].lo || v > KEYS[k].hi || (KEYS[k].lo_open && v == KEYS[k].lo))
            return kv_fail(&r, "%s: %.*s outside %c%g, %g]", KEYS[k].name, KV_SHOWN(f[1]),
                           KEYS[k].lo_open ? '(' : '[', KEYS[k].lo, KEYS[k].hi);
        set_value(d, KEYS[k].offset, v);
    }
    return true;
}

bool dispersion_parse(const char *text, dispersion_t *d, char *err, size_t err_len)
{
    return parse(text, strlen(text), d, err, err_len);
}

bool dispersion_load(const char *path, dispersion_t *d, char *err, size_t err_len)
{
    size_t len;
    char *text = kv_read_file(path, &len, err, err_len);
    if (!text) return false;
    const bool ok = parse(text, len, d, err, err_len);
    free(text);
    return ok;
}

void dispersion_apply_model(const dispersion_t *d, aero_model_t *m)
{
    for (size_t i = 0; i < m->n_aero; i++) {
        aero_row_t *r = &m->aero[i];
        r->cd_off *= d->cd_scale;
        r->cd_on *= d->cd_scale;
        r->canard_fin_cna *= d->canard_eff_scale;
        r->canard_roll_forcing *= d->canard_eff_scale;
    }
    if (!isnan(d->canard_stall_deg)) m->canard_stall_deg = d->canard_stall_deg;
    for (size_t i = 0; i < m->n_mass; i++) {
        mass_row_t *r = &m->mass[i];
        r->ixx_kgm2 *= d->inertia_scale;
        r->iyy_kgm2 *= d->inertia_scale;
        /* Positive shift moves the CG toward the nose: the static margin grows by the shift. */
        r->x_cg_m -= d->stability_shift_cal * m->ref_diameter_m;
        r->t_s *= d->burn_time_scale;
        r->thrust_n *= d->impulse_scale / d->burn_time_scale;
    }
}

void dispersion_apply_plant(const dispersion_t *d, plant_config_t *cfg)
{
    const double from           = d->wind_from_deg * SIM_DEG2RAD;
    cfg->rail_tilt_deg          = d->rail_tilt_deg;
    cfg->rail_azimuth_deg       = d->rail_azimuth_deg;
    cfg->pad_roll_deg           = d->pad_roll_deg;
    cfg->wind_w[0]              = -d->wind_mps * cos(from);
    cfg->wind_w[1]              = -d->wind_mps * sin(from);
    cfg->wind_w[2]              = 0.0;
    cfg->thrust_misalign_deg    = d->thrust_misalign_deg;
    cfg->thrust_misalign_az_deg = d->thrust_misalign_az_deg;
    cfg->k_int                  = d->roll_interaction;
    cfg->tail_cant_deg          = d->tail_cant_deg;
}

void dispersion_apply_sensors(const dispersion_t *d, uint32_t ignition_tick, double substep_s,
                              sensors_config_t *cfg)
{
    cfg->gyro_bias_rads[0] = d->gyro_bias_x_dps * SIM_DEG2RAD;
    cfg->gyro_bias_rads[1] = d->gyro_bias_y_dps * SIM_DEG2RAD;
    cfg->gyro_bias_rads[2] = d->gyro_bias_z_dps * SIM_DEG2RAD;
    cfg->accel_noise_mps2 *= d->accel_noise_scale;
    cfg->imu_delay_substeps = (unsigned)lround(d->imu_delay_ms / 1000.0 / substep_s);
    cfg->baro_fail_tick     = isinf(d->baro_fail_t_s)
                                  ? UINT32_MAX
                                  : ignition_tick + (uint32_t)ceil(d->baro_fail_t_s * 1000.0 / CONTROL_TICK_MS);
}
