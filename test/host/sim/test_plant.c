// ISA atmosphere and the 6DOF plant against closed-form cases on a synthetic aero model.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../test_assert.h"

#include "aero_file.h"
#include "atmos.h"
#include "config/airframe.h"
#include "plant.h"
#include "sim_math.h"
#include "synthetic_model.h"

#define H_S             0.0005
#define FLIGHT_HEIGHT_M 500.0

static const double ZERO_DELTA[4] = {0.0};
static const double X_AXIS[3]     = {1.0, 0.0, 0.0};
static const double Z_AXIS[3]     = {0.0, 0.0, 1.0};
static const dquat_t Q_IDENTITY   = {1.0, 0.0, 0.0, 0.0};

static aero_model_t model;
static plant_config_t cfg;
static plant_t p;
static char err[256];

static void setup(void)
{
    synthetic_model(&model, &cfg);
    plant_init(&p, &cfg);
}

static void zero_aero(void)
{
    for (size_t i = 0; i < model.n_aero; i++) model.aero[i] = (aero_row_t){.mach = model.aero[i].mach};
}

static void zero_thrust(void)
{
    for (size_t i = 0; i < model.n_mass; i++) model.mass[i].thrust_n = 0.0;
}

/* Off the rail after burnout, FLIGHT_HEIGHT_M above the site: velocity vel_w, attitude q, no rotation. */
static void in_flight(const double vel_w[3], dquat_t q)
{
    p.on_rail  = false;
    p.t_s      = 3.0;
    p.pos_w[0] = p.pos_w[1] = 0.0;
    p.pos_w[2]              = FLIGHT_HEIGHT_M;
    memcpy(p.vel_w, vel_w, sizeof p.vel_w);
    p.q = q;
    memset(p.w_b, 0, sizeof p.w_b);
}

static bool step(const double delta[4], int n)
{
    for (int i = 0; i < n; i++) {
        if (!plant_step(&p, &cfg, delta, H_S, err, sizeof err)) {
            fprintf(stderr, "plant_step failed at t = %.4f s: %s\n", p.t_s, err);
            return false;
        }
    }
    return true;
}

static atmos_t air_at(double altitude_m)
{
    atmos_t a = {0};
    CHECK(atmos_isa(altitude_m, &a));
    return a;
}

static double deg(double d) { return d * SIM_DEG2RAD; }

static void rail_axis(double tilt_deg, double az_deg, double e[3])
{
    e[0] = sin(deg(tilt_deg)) * cos(deg(az_deg));
    e[1] = sin(deg(tilt_deg)) * sin(deg(az_deg));
    e[2] = cos(deg(tilt_deg));
}

static void test_isa(void)
{
    atmos_t a;
    CHECK(atmos_isa(0.0, &a));
    CHECK_NEAR(a.p_pa, 101325.0, 1e-4);
    CHECK_NEAR(a.t_k, 288.15, 1e-4);
    CHECK_NEAR(a.rho_kgm3, 1.2250, 1e-4);
    CHECK_NEAR(a.a_mps, 340.294, 1e-3);
    CHECK(atmos_isa(1000.0, &a));
    CHECK_NEAR(a.p_pa, 89874.6, 1.0);
    CHECK(atmos_isa(-2000.0, &a));
    CHECK(atmos_isa(11000.0, &a));
    CHECK(!atmos_isa(-2000.1, &a));
    CHECK(!atmos_isa(12000.0, &a));
    CHECK(!atmos_isa(NAN, &a));
}

static void test_init_attitude(void)
{
    double x_w[3], z_w[3], e[3];
    setup();
    cfg.pad_roll_deg = 30.0;
    plant_init(&p, &cfg);
    dquat_rotate(p.q, X_AXIS, x_w);
    CHECK_NEAR(x_w[0], cos(deg(30.0)), 1e-12);
    CHECK_NEAR(x_w[1], sin(deg(30.0)), 1e-12);
    CHECK_NEAR(x_w[2], 0.0, 1e-12);

    cfg.rail_tilt_deg    = 10.0;
    cfg.rail_azimuth_deg = 30.0;
    plant_init(&p, &cfg);
    dquat_rotate(p.q, Z_AXIS, z_w);
    rail_axis(10.0, 30.0, e);
    for (int i = 0; i < 3; i++) {
        CHECK_NEAR(z_w[i], e[i], 1e-12);
        CHECK(p.pos_w[i] == 0.0 && p.vel_w[i] == 0.0 && p.w_b[i] == 0.0);
    }
    CHECK(p.on_rail);
    CHECK(p.t_s == 0.0);
}

static void test_rest_diagnostics(void)
{
    double up_b[3];
    setup();
    cfg.rail_tilt_deg    = 10.0;
    cfg.rail_azimuth_deg = 30.0;
    cfg.pad_roll_deg     = 20.0;
    plant_init(&p, &cfg);
    dquat_rotate(dquat_conj(p.q), Z_AXIS, up_b);
    CHECK_NEAR(up_b[2], cos(deg(10.0)), 1e-12);
    CHECK_NEAR(dvec3_norm(p.diag.specific_force_b), ATMOS_G0_MS2, 1e-12);
    for (int i = 0; i < 3; i++) {
        CHECK_NEAR(p.diag.specific_force_b[i], ATMOS_G0_MS2 * up_b[i], 1e-12);
        CHECK(p.diag.moment_b[i] == 0.0);
    }
    CHECK(p.diag.mass_kg == model.mass[0].mass_kg);
    CHECK(p.diag.thrust_n == 0.0 && p.diag.airspeed_mps == 0.0 && p.diag.qbar_pa == 0.0);
    CHECK(p.diag.mach == 0.0 && p.diag.alpha_rad == 0.0);
}

static void test_free_fall(void)
{
    setup();
    zero_aero();
    zero_thrust();
    p.on_rail = false;
    CHECK(step(ZERO_DELTA, 2000));
    CHECK_NEAR(p.t_s, 1.0, 1e-12);
    CHECK_NEAR(p.vel_w[2], -ATMOS_G0_MS2, 1e-9);
    for (int i = 0; i < 3; i++) CHECK_NEAR(p.diag.specific_force_b[i], 0.0, 1e-12);
}

static void test_rail_motion(void)
{
    double e[3], sf_w[3], cross[3];
    setup();
    cfg.rail_tilt_deg          = 10.0;
    cfg.rail_azimuth_deg       = 30.0;
    cfg.pad_roll_deg           = 20.0;
    cfg.wind_w[0]              = 4.0;
    cfg.wind_w[1]              = -3.0;
    cfg.thrust_misalign_deg    = 1.0;
    cfg.thrust_misalign_az_deg = 60.0;
    plant_init(&p, &cfg);
    const dquat_t q0 = p.q;
    rail_axis(10.0, 30.0, e);

    CHECK(step(ZERO_DELTA, 1));
    const double qbar = 0.5 * air_at(model.site_altitude_m).rho_kgm3 * 25.0;
    const double drag = qbar * model.ref_area_m2 * model.aero[0].cd_on;
    dquat_rotate(q0, p.diag.specific_force_b, sf_w);
    CHECK_NEAR(dvec3_dot(sf_w, e), (200.0 * cos(deg(1.0)) - drag) / 5.0, 1e-12);

    CHECK(step(ZERO_DELTA, 199));
    CHECK_NEAR(p.t_s, 0.1, 1e-12);
    CHECK(p.on_rail);
    dvec3_cross(p.pos_w, e, cross);
    const double along = dvec3_dot(p.pos_w, e);
    CHECK(along > 0.0);
    CHECK_LT(atan2(dvec3_norm(cross), along), 1e-9);
    for (int i = 0; i < 3; i++) CHECK(p.w_b[i] == 0.0);
    CHECK_NEAR(p.q.w, q0.w, 1e-15);
    CHECK_NEAR(p.q.x, q0.x, 1e-15);
    CHECK_NEAR(p.q.y, q0.y, 1e-15);
    CHECK_NEAR(p.q.z, q0.z, 1e-15);
}

static void test_rail_holds_without_thrust(void)
{
    double sf_w[3];
    setup();
    zero_thrust();
    cfg.rail_tilt_deg = 10.0;
    plant_init(&p, &cfg);
    CHECK(step(ZERO_DELTA, 200));
    for (int i = 0; i < 3; i++) CHECK(p.pos_w[i] == 0.0 && p.vel_w[i] == 0.0);
    dquat_rotate(p.q, p.diag.specific_force_b, sf_w);
    CHECK_NEAR(sf_w[0], 0.0, 1e-12);
    CHECK_NEAR(sf_w[1], 0.0, 1e-12);
    CHECK_NEAR(sf_w[2], ATMOS_G0_MS2, 1e-12);
}

static void test_rail_exit(void)
{
    setup();
    double before = 0.0;
    for (int n = 0; p.on_rail && n < 10000; n++) {
        before = p.pos_w[2];
        if (!step(ZERO_DELTA, 1)) break;
    }
    CHECK(!p.on_rail);
    CHECK_LT(before, model.rail_length_m);
    CHECK(p.pos_w[2] >= model.rail_length_m);
}

static void test_rail_exit_tilted(void)
{
    double e[3];
    setup();
    cfg.rail_tilt_deg    = 10.0;
    cfg.rail_azimuth_deg = 30.0;
    plant_init(&p, &cfg);
    rail_axis(10.0, 30.0, e);
    double before = 0.0;
    for (int n = 0; p.on_rail && n < 10000; n++) {
        before = dvec3_dot(p.pos_w, e);
        if (!step(ZERO_DELTA, 1)) break;
    }
    CHECK(!p.on_rail);
    CHECK_LT(before, model.rail_length_m);
    CHECK(dvec3_dot(p.pos_w, e) >= model.rail_length_m);
    CHECK_NEAR(atan2(p.pos_w[1], p.pos_w[0]), deg(30.0), 1e-9);
}

/* After burnout the axial drag uses cd_off. */
static void test_drag_after_burnout(void)
{
    setup();
    const double vel_w[3] = {0.0, 0.0, 100.0};
    in_flight(vel_w, Q_IDENTITY);
    CHECK(p.t_s > model.mass[model.n_mass - 1].t_s);
    CHECK(step(ZERO_DELTA, 1));
    const double qbar = 0.5 * air_at(model.site_altitude_m + FLIGHT_HEIGHT_M).rho_kgm3 * 100.0 * 100.0;
    const double drag = qbar * model.ref_area_m2 * model.aero[0].cd_off;
    CHECK_NEAR(p.diag.specific_force_b[2], -drag / model.mass[model.n_mass - 1].mass_kg, 1e-9);
}

/* Wind blowing toward world +x: the airframe is pushed downwind and its nose turns into the wind. */
static void test_wind_direction(void)
{
    setup();
    const double vel_w[3] = {0.0, 0.0, 100.0};
    cfg.wind_w[0]         = 10.0;
    in_flight(vel_w, Q_IDENTITY);
    CHECK(step(ZERO_DELTA, 1));
    CHECK(p.diag.specific_force_b[0] > 0.0);
    CHECK(p.diag.moment_b[1] < 0.0); /* rotation about -y tilts body +Z toward -x */
    CHECK_NEAR(p.diag.alpha_rad, atan2(10.0, 100.0), 1e-12);
}

/* Body axis 5 deg from the velocity in the world y-z plane: projection of moment_b on the unit
   axis that turns the body axis toward the velocity. */
static double restoring_moment(double *alpha_rad)
{
    const double vel_w[3] = {0.0, 0.0, 100.0};
    const dquat_t q       = dquat_from_axis_angle(X_AXIS, deg(5.0));
    double v_b[3], k_b[3];
    in_flight(vel_w, q);
    CHECK(step(ZERO_DELTA, 1));
    dquat_rotate(dquat_conj(q), vel_w, v_b);
    dvec3_cross(Z_AXIS, v_b, k_b);
    *alpha_rad = p.diag.alpha_rad;
    return dvec3_dot(p.diag.moment_b, k_b) / dvec3_norm(k_b);
}

static void test_weathercock(void)
{
    setup();
    const aero_row_t *r = &model.aero[0];
    const double x_cg = model.mass[1].x_cg_m, a = deg(5.0);
    const double qbar_s =
        0.5 * air_at(model.site_altitude_m + FLIGHT_HEIGHT_M).rho_kgm3 * 100.0 * 100.0 * model.ref_area_m2;
    const double want =
        qbar_s * ((r->tail_x_cp_m - x_cg) * r->tail_cna * a - (x_cg - r->nose_x_cp_m) * r->nose_cna * a -
                  (x_cg - model.canard_x_cp_m) * 2.0 * r->canard_fin_cna * sin(a));
    double alpha;
    const double m = restoring_moment(&alpha);
    CHECK(m > 0.0);
    CHECK_NEAR(m, want, 1e-9 * want);
    CHECK_NEAR(alpha, a, 1e-12);
}

static void test_canard_crossflow(void)
{
    setup();
    for (size_t i = 0; i < model.n_aero; i++) model.aero[i].nose_cna = model.aero[i].tail_cna = 0.0;
    const double qbar_s =
        0.5 * air_at(model.site_altitude_m + FLIGHT_HEIGHT_M).rho_kgm3 * 100.0 * 100.0 * model.ref_area_m2;
    const double lever = model.mass[1].x_cg_m - model.canard_x_cp_m;
    const double want  = -lever * 2.0 * model.aero[0].canard_fin_cna * sin(deg(5.0)) * qbar_s;
    double alpha;
    CHECK_NEAR(restoring_moment(&alpha), want, 1e-9 * fabs(want));
}

static void test_pitch_damping(void)
{
    setup();
    const double vel_w[3] = {0.0, 0.0, 100.0}, rate = 0.5;
    in_flight(vel_w, Q_IDENTITY);
    p.w_b[1] = rate;
    CHECK(step(ZERO_DELTA, 1));
    const aero_row_t *r = &model.aero[0];
    const double x_cg   = model.mass[1].x_cg_m;
    const double qbar_s =
        0.5 * air_at(model.site_altitude_m + FLIGHT_HEIGHT_M).rho_kgm3 * 100.0 * 100.0 * model.ref_area_m2;
    const double l_n = x_cg - r->nose_x_cp_m, l_t = r->tail_x_cp_m - x_cg;
    const double l_c  = x_cg - model.canard_x_cp_m;
    const double want = -qbar_s * (l_n * r->nose_cna * atan2(l_n * rate, 100.0) +
                                   l_t * r->tail_cna * atan2(l_t * rate, 100.0) +
                                   2.0 * r->canard_fin_cna * l_c * l_c * rate / 100.0);
    CHECK(p.diag.moment_b[1] < 0.0);
    CHECK_NEAR(p.diag.moment_b[1], want, 1e-9 * fabs(want));
    CHECK_NEAR(p.diag.moment_b[0], 0.0, 1e-9 * fabs(want));
    CHECK_NEAR(p.diag.moment_b[2], 0.0, 1e-9 * fabs(want));
}

static void test_roll(void)
{
    setup();
    const double vel_w[3] = {0.0, 0.0, 100.0};
    const double delta[4] = {0.05, 0.05, 0.05, 0.05};
    const atmos_t air     = air_at(model.site_altitude_m + FLIGHT_HEIGHT_M);
    const double qbar     = 0.5 * air.rho_kgm3 * 100.0 * 100.0;
    const double s = model.ref_area_m2, d = model.ref_diameter_m;
    const aero_row_t *r    = &model.aero[0];
    const double l_canards = 4.0 * qbar * s * d * r->canard_roll_forcing * 0.05;

    in_flight(vel_w, Q_IDENTITY);
    CHECK(step(delta, 1));
    CHECK(p.diag.moment_b[2] > 0.0);
    CHECK_NEAR(p.diag.moment_b[2], l_canards, 1e-9 * l_canards);

    cfg.k_int = -0.5;
    in_flight(vel_w, Q_IDENTITY);
    CHECK(step(delta, 1));
    CHECK_NEAR(p.diag.moment_b[2], 0.5 * l_canards, 1e-9 * l_canards);

    cfg.tail_cant_deg = 0.25;
    in_flight(vel_w, Q_IDENTITY);
    p.w_b[2] = 2.0;
    CHECK(step(ZERO_DELTA, 1));
    const double want = qbar * s * d * r->tail_roll_forcing * 0.25 * SIM_DEG2RAD +
                        0.5 * air.rho_kgm3 * 100.0 * s * d * d * (r->tail_clp + r->canard_clp) * 2.0;
    CHECK_NEAR(p.diag.moment_b[2], want, 1e-9 * fabs(want));
}

/* moment_b after one step from straight flight at 100 m/s with deflections sign[i] * magnitude. */
static void moment_with(const double sign[4], double magnitude, double out[3])
{
    const double vel_w[3] = {0.0, 0.0, 100.0};
    double delta[4];
    for (int i = 0; i < 4; i++) delta[i] = sign[i] * magnitude;
    in_flight(vel_w, Q_IDENTITY);
    CHECK(step(delta, 1));
    memcpy(out, p.diag.moment_b, sizeof p.diag.moment_b);
}

static void test_canard_limits(void)
{
    const double sign[4] = {1.0, -1.0, 1.0, 1.0};
    double beyond[3], at[3];
    setup();
    moment_with(sign, 0.5, beyond);
    moment_with(sign, deg(15.0), at);
    for (int i = 0; i < 3; i++) CHECK_NEAR(beyond[i], at[i], 1e-12 * dvec3_norm(at));

    model.canard_stall_deg = 45.0;
    moment_with(sign, 0.7, beyond);
    moment_with(sign, deg(30.0), at);
    for (int i = 0; i < 3; i++) CHECK_NEAR(beyond[i], at[i], 1e-12 * dvec3_norm(at));
}

static void test_thrust_misalignment_moment(void)
{
    const double vel_w[3] = {0.0, 0.0, 50.0}, mis = deg(0.25), az = deg(60.0), t = 1.0;
    const double toward_az[3] = {cos(az), sin(az), 0.0};
    double want[3], nose_turn[3];
    setup();
    zero_aero();
    cfg.thrust_misalign_deg    = 0.25;
    cfg.thrust_misalign_az_deg = 60.0;
    in_flight(vel_w, Q_IDENTITY);
    p.t_s = t;
    CHECK(step(ZERO_DELTA, 1));

    const mass_row_t mp    = aero_mass_at(&model, t);
    const double nozzle[3] = {0.0, 0.0, mp.x_cg_m - model.length_m};
    const double thrust[3] = {mp.thrust_n * sin(mis) * cos(az), mp.thrust_n * sin(mis) * sin(az),
                              mp.thrust_n * cos(mis)};
    dvec3_cross(nozzle, thrust, want);
    const double magnitude = mp.thrust_n * sin(mis) * (model.length_m - mp.x_cg_m);
    CHECK(magnitude > 0.0);
    CHECK_NEAR(dvec3_norm(p.diag.moment_b), magnitude, 1e-9 * magnitude);
    for (int i = 0; i < 3; i++) CHECK_NEAR(p.diag.moment_b[i], want[i], 1e-9 * magnitude);
    dvec3_cross(p.diag.moment_b, Z_AXIS, nose_turn);
    CHECK_NEAR(dvec3_dot(nose_turn, toward_az), -magnitude, 1e-9 * magnitude);
}

/* Angular momentum in world axes and rotational kinetic energy of p with constant inertia. */
static double spin_state(double ixx, double iyy, double h_w[3])
{
    const double h_b[3] = {iyy * p.w_b[0], iyy * p.w_b[1], ixx * p.w_b[2]};
    dquat_rotate(p.q, h_b, h_w);
    return 0.5 * dvec3_dot(p.w_b, h_b);
}

static void test_free_spin(void)
{
    double h0[3], h1[3], dh[3];
    setup();
    zero_aero();
    zero_thrust();
    p.on_rail        = false;
    p.t_s            = 3.0;
    p.w_b[0]         = 0.1;
    p.w_b[2]         = 3.0;
    const double ixx = model.mass[1].ixx_kgm2, iyy = model.mass[1].iyy_kgm2;
    const double e0 = spin_state(ixx, iyy, h0);
    CHECK(step(ZERO_DELTA, 2000));
    const double e1 = spin_state(ixx, iyy, h1);
    CHECK_NEAR(e1, e0, 1e-6 * e0);
    for (int i = 0; i < 3; i++) dh[i] = h1[i] - h0[i];
    CHECK_LT(dvec3_norm(dh), 1e-6 * dvec3_norm(h0));
}

static void test_errors(void)
{
    const double fast[3] = {0.0, 0.0, 300.0}, slow[3] = {0.0, 0.0, 100.0};
    setup();
    in_flight(fast, Q_IDENTITY);
    CHECK(!plant_step(&p, &cfg, ZERO_DELTA, H_S, err, sizeof err));
    CHECK(strstr(err, "Mach") != NULL);
    CHECK(p.t_s == 3.0 && p.vel_w[2] == 300.0 && p.pos_w[2] == FLIGHT_HEIGHT_M);

    in_flight(slow, Q_IDENTITY);
    p.pos_w[2] = 12000.0;
    CHECK(!plant_step(&p, &cfg, ZERO_DELTA, H_S, err, sizeof err));
    CHECK(strstr(err, "altitude") != NULL);

    in_flight(slow, Q_IDENTITY);
    p.w_b[0] = NAN;
    CHECK(!plant_step(&p, &cfg, ZERO_DELTA, H_S, err, sizeof err));
    CHECK(strstr(err, "non-finite") != NULL);
}

int main(void)
{
    test_isa();
    test_init_attitude();
    test_rest_diagnostics();
    test_free_fall();
    test_rail_motion();
    test_rail_holds_without_thrust();
    test_rail_exit();
    test_rail_exit_tilted();
    test_drag_after_burnout();
    test_wind_direction();
    test_weathercock();
    test_canard_crossflow();
    test_pitch_damping();
    test_roll();
    test_canard_limits();
    test_thrust_misalignment_moment();
    test_free_spin();
    test_errors();
    return test_report("test_plant");
}
