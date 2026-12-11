#include "plant.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "atmos.h"

/* State vector: CG position and velocity (world), q (w, x, y, z), body rate. */
enum { S_POS = 0, S_VEL = 3, S_Q = 6, S_W = 10, N_STATE = 13 };

typedef struct {
    double mach, qbar_pa, airspeed_ms, alpha_rad, thrust_n, mass_kg;
    double specific_force_b[3], moment_b[3];
} diag_t;

/* v limited to [-limit, limit]; NaN passes through. */
static double clamp_abs(double v, double limit)
{
    return v > limit ? limit : v < -limit ? -limit : v;
}

static void rail_axis(const plant_config_t *cfg, double e[3])
{
    const double tilt = cfg->rail_tilt_deg * SIM_DEG2RAD, az = cfg->rail_azimuth_deg * SIM_DEG2RAD;
    e[0] = sin(tilt) * cos(az);
    e[1] = sin(tilt) * sin(az);
    e[2] = cos(tilt);
}

void plant_init(plant_t *p, const plant_config_t *cfg)
{
    const double up[3] = {0.0, 0.0, 1.0};
    const double az = cfg->rail_azimuth_deg * SIM_DEG2RAD;
    const double tilt_axis[3] = {-sin(az), cos(az), 0.0};
    const double rest_force_w[3] = {0.0, 0.0, ATMOS_G0_MS2};
    memset(p, 0, sizeof *p);
    p->q = dquat_mul(dquat_from_axis_angle(tilt_axis, cfg->rail_tilt_deg * SIM_DEG2RAD),
                     dquat_from_axis_angle(up, cfg->pad_roll_deg * SIM_DEG2RAD));
    p->on_rail = 0.0 < cfg->aero->rail_length_m;
    p->mass_kg = aero_mass_at(cfg->aero, 0.0).mass_kg;
    dquat_rotate(dquat_conj(p->q), rest_force_w, p->specific_force_b);
}

/* Air velocity relative to the body point lever ahead of the CG along z_b, body axes. */
static void local_flow(const double v_cg[3], const double w[3], double lever, double out[3])
{
    out[0] = -(v_cg[0] + lever * w[1]);
    out[1] = -(v_cg[1] - lever * w[0]);
    out[2] = -v_cg[2];
}

/* Adds f, applied lever ahead of the CG along z_b, to force and moment. */
static void apply_at(double lever, const double f[3], double force[3], double moment[3])
{
    for (int i = 0; i < 3; i++)
        force[i] += f[i];
    moment[0] -= lever * f[1];
    moment[1] += lever * f[0];
}

/* Normal force of a nose or tail set with slope cna, centre of pressure lever ahead of the CG. */
static void body_normal_force(double qbar_s, double cna, double lever, const double v_cg[3],
                              const double w[3], double force[3], double moment[3])
{
    double flow[3];
    local_flow(v_cg, w, lever, flow);
    const double cross = hypot(flow[0], flow[1]);
    if (cross == 0.0)
        return;
    const double per_cross = qbar_s * cna * atan2(cross, -flow[2]) / cross;
    const double f[3] = {per_cross * flow[0], per_cross * flow[1], 0.0};
    apply_at(lever, f, force, moment);
}

/* Aerodynamic force and moment about the CG, body axes; needs speed > 0. */
static void aero_loads(const plant_config_t *cfg, const aero_row_t *r, const double delta[4],
                       bool burning, double x_cg, double rho, double speed, const double v_cg[3],
                       const double w[3], double force[3], double moment[3])
{
    const aero_model_t *m = cfg->aero;
    const double s = m->ref_area_m2, d = m->ref_diameter_m;
    const double qbar_s = 0.5 * rho * speed * speed * s;

    force[2] -= qbar_s * (burning ? r->cd_on : r->cd_off);
    body_normal_force(qbar_s, r->nose_cna, x_cg - r->nose_x_cp_m, v_cg, w, force, moment);
    body_normal_force(qbar_s, r->tail_cna, x_cg - r->tail_x_cp_m, v_cg, w, force, moment);

    const double lever = x_cg - m->canard_x_cp_m, stall = m->canard_stall_deg * SIM_DEG2RAD;
    double flow[3], roll_forcing = 0.0;
    local_flow(v_cg, w, lever, flow);
    for (int i = 0; i < 4; i++) {
        const double phi = cfg->canard_roll_pos_deg[i] * SIM_DEG2RAD;
        const double n[3] = {-sin(phi), cos(phi), 0.0};  /* z_b x r_i */
        const double alpha = clamp_abs((flow[0] * n[0] + flow[1] * n[1]) / speed + delta[i], stall);
        const double normal = qbar_s * r->canard_fin_cna * alpha;
        const double f[3] = {normal * n[0], normal * n[1], 0.0};
        apply_at(lever, f, force, moment);
        roll_forcing += qbar_s * d * r->canard_roll_forcing * alpha;
    }
    moment[2] += (1.0 + cfg->k_int) * roll_forcing
               + 0.5 * rho * speed * s * d * d * (r->tail_clp + r->canard_clp) * w[2]
               + qbar_s * d * cfg->roll_trim_cl;
}

static bool derivative(const plant_config_t *cfg, const double delta[4], double t, bool on_rail,
                       const double s[N_STATE], double ds[N_STATE], diag_t *diag,
                       char *err, size_t err_len)
{
    const aero_model_t *m = cfg->aero;
    for (int i = 0; i < N_STATE; i++) {
        if (!isfinite(s[i])) {
            snprintf(err, err_len, "t = %.4f s: non-finite state", t);
            return false;
        }
    }
    const double altitude = m->site_altitude_m + s[S_POS + 2];
    atmos_t air;
    if (!atmos_isa(altitude, &air)) {
        snprintf(err, err_len, "t = %.4f s: altitude %.1f m outside the ISA troposphere", t, altitude);
        return false;
    }
    const dquat_t q = dquat_normalize((dquat_t){s[S_Q], s[S_Q + 1], s[S_Q + 2], s[S_Q + 3]});
    const double *w = &s[S_W];
    double v_air_w[3], v_cg[3];
    for (int i = 0; i < 3; i++)
        v_air_w[i] = s[S_VEL + i] - cfg->wind_w[i];
    dquat_rotate(dquat_conj(q), v_air_w, v_cg);
    const double speed = dvec3_norm(v_cg), mach = speed / air.a_ms;
    aero_row_t row;
    if (!aero_at_mach(m, mach, &row)) {
        snprintf(err, err_len, "t = %.4f s: Mach %.4f above the aero table (last row %.4f)",
                 t, mach, m->aero[m->n_aero - 1].mach);
        return false;
    }
    const mass_row_t mp = aero_mass_at(m, t);

    const double mis = cfg->thrust_misalign_deg * SIM_DEG2RAD;
    const double mis_az = cfg->thrust_misalign_az_deg * SIM_DEG2RAD;
    const double thrust[3] = {mp.thrust_n * sin(mis) * cos(mis_az), mp.thrust_n * sin(mis) * sin(mis_az),
                              mp.thrust_n * cos(mis)};
    double force[3] = {0.0, 0.0, 0.0}, moment[3] = {0.0, 0.0, 0.0};
    apply_at(mp.x_cg_m - m->length_m, thrust, force, moment);
    if (speed > 0.0)
        aero_loads(cfg, &row, delta, t < m->mass[m->n_mass - 1].t_s, mp.x_cg_m, air.rho_kgm3, speed,
                   v_cg, w, force, moment);

    double f_w[3], acc[3];
    dquat_rotate(q, force, f_w);
    if (on_rail) {
        double e[3];
        rail_axis(cfg, e);
        double a = dvec3_dot(f_w, e) / mp.mass_kg - ATMOS_G0_MS2 * e[2];
        /* The rail stop holds the rocket until thrust overcomes the weight component along the rail. */
        if (a < 0.0 && dvec3_dot(&s[S_VEL], e) <= 0.0)
            a = 0.0;
        for (int i = 0; i < 3; i++)
            acc[i] = a * e[i];
        for (int i = S_Q; i < N_STATE; i++)
            ds[i] = 0.0;
    } else {
        for (int i = 0; i < 3; i++)
            acc[i] = f_w[i] / mp.mass_kg;
        acc[2] -= ATMOS_G0_MS2;
        const dquat_t q_dot = dquat_mul(q, (dquat_t){0.0, w[0], w[1], w[2]});
        ds[S_Q] = 0.5 * q_dot.w;
        ds[S_Q + 1] = 0.5 * q_dot.x;
        ds[S_Q + 2] = 0.5 * q_dot.y;
        ds[S_Q + 3] = 0.5 * q_dot.z;
        const double inertia[3] = {mp.iyy_kgm2, mp.iyy_kgm2, mp.ixx_kgm2};
        const double h[3] = {inertia[0] * w[0], inertia[1] * w[1], inertia[2] * w[2]};
        double gyro[3];
        dvec3_cross(w, h, gyro);
        for (int i = 0; i < 3; i++)
            ds[S_W + i] = (moment[i] - gyro[i]) / inertia[i];
    }
    for (int i = 0; i < 3; i++) {
        ds[S_POS + i] = s[S_VEL + i];
        ds[S_VEL + i] = acc[i];
    }

    diag->mach = mach;
    diag->qbar_pa = 0.5 * air.rho_kgm3 * speed * speed;
    diag->airspeed_ms = speed;
    diag->alpha_rad = atan2(hypot(v_cg[0], v_cg[1]), v_cg[2]);
    diag->thrust_n = mp.thrust_n;
    diag->mass_kg = mp.mass_kg;
    const double sf_w[3] = {acc[0], acc[1], acc[2] + ATMOS_G0_MS2};
    dquat_rotate(dquat_conj(q), sf_w, diag->specific_force_b);
    memcpy(diag->moment_b, moment, sizeof moment);
    return true;
}

bool plant_step(plant_t *p, const plant_config_t *cfg, const double delta_rad[4], double h_s,
                char *err, size_t err_len)
{
    static const double NODE[4] = {0.0, 0.5, 0.5, 1.0}, WEIGHT[4] = {1.0, 2.0, 2.0, 1.0};
    const double max_delta = cfg->aero->canard_max_deflection_deg * SIM_DEG2RAD;
    double delta[4];
    for (int i = 0; i < 4; i++)
        delta[i] = clamp_abs(delta_rad[i], max_delta);

    double s0[N_STATE], s[N_STATE], k[N_STATE] = {0.0}, sum[N_STATE] = {0.0};
    memcpy(&s0[S_POS], p->pos_w, sizeof p->pos_w);
    memcpy(&s0[S_VEL], p->vel_w, sizeof p->vel_w);
    s0[S_Q] = p->q.w;
    s0[S_Q + 1] = p->q.x;
    s0[S_Q + 2] = p->q.y;
    s0[S_Q + 3] = p->q.z;
    memcpy(&s0[S_W], p->w_b, sizeof p->w_b);

    diag_t first, later;
    for (int j = 0; j < 4; j++) {
        for (int i = 0; i < N_STATE; i++)
            s[i] = s0[i] + NODE[j] * h_s * k[i];
        if (!derivative(cfg, delta, p->t_s + NODE[j] * h_s, p->on_rail, s, k, j == 0 ? &first : &later,
                        err, err_len))
            return false;
        for (int i = 0; i < N_STATE; i++)
            sum[i] += WEIGHT[j] * k[i];
    }
    for (int i = 0; i < N_STATE; i++)
        s[i] = s0[i] + h_s / 6.0 * sum[i];
    const dquat_t q = dquat_normalize((dquat_t){s[S_Q], s[S_Q + 1], s[S_Q + 2], s[S_Q + 3]});
    s[S_Q] = q.w;
    s[S_Q + 1] = q.x;
    s[S_Q + 2] = q.y;
    s[S_Q + 3] = q.z;
    for (int i = 0; i < N_STATE; i++) {
        if (!isfinite(s[i])) {
            snprintf(err, err_len, "t = %.4f s: non-finite state", p->t_s + h_s);
            return false;
        }
    }

    p->t_s += h_s;
    memcpy(p->pos_w, &s[S_POS], sizeof p->pos_w);
    memcpy(p->vel_w, &s[S_VEL], sizeof p->vel_w);
    p->q = q;
    memcpy(p->w_b, &s[S_W], sizeof p->w_b);
    if (p->on_rail) {
        double e[3];
        rail_axis(cfg, e);
        p->on_rail = dvec3_dot(p->pos_w, e) < cfg->aero->rail_length_m;
    }
    p->mach = first.mach;
    p->qbar_pa = first.qbar_pa;
    p->airspeed_ms = first.airspeed_ms;
    p->alpha_rad = first.alpha_rad;
    p->thrust_n = first.thrust_n;
    p->mass_kg = first.mass_kg;
    memcpy(p->specific_force_b, first.specific_force_b, sizeof p->specific_force_b);
    memcpy(p->moment_b, first.moment_b, sizeof p->moment_b);
    return true;
}
