// .aero parser and table interpolation; with "load <path>" parses that file instead.
#define _POSIX_C_SOURCE 200809L /* mkstemp, fdopen */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../test_assert.h"

#include "aero_file.h"

#define AERO_NCOL 12
#define MASS_NCOL 6

#define L_MAGIC "acs5_aero 3\n"
#define L_NAME  "name test-rocket\n"
#define L_SCALARS_1          \
    "ref_diameter_m 0.102\n" \
    "ref_area_m2 0.00817128249198705\n"
#define L_LENGTH "length_m 1.7000000000000002\n"
#define L_RAIL   "rail_length_m 3.\n"
#define L_SCALARS_2                     \
    "site_altitude_m 120.5\n"           \
    "canard_max_deflection_deg +15\n"   \
    "canard_stall_deg 12.5\n"           \
    "canard_x_cp_m .5077272727272727\n" \
    "canard_mac_radius_m 7.372727272727272E-2\n"
#define L_AERO_TABLE "table aero 2\n"
#define L_AERO_HEAD                                                  \
    "mach nose_cna nose_x_cp_m tail_cna tail_x_cp_m canard_fin_cna " \
    "tail_clp canard_clp canard_roll_forcing tail_roll_forcing cd_off cd_on\n"
#define L_AERO_0                                                               \
    "0.0 2.0 0.1864 17.427828073498095 1.5793333333333333 1.2162177827571694 " \
    "-49.62006182171864 -2.6367184377663877 0.8791021584813408 5.25 "          \
    "0.49763424383868243 0.4640010258456028\n"
#define L_AERO_1     "0.1 2.5 0.19 17.5 1.6 1.25 -50.5 -2.75 0.9 5.5 0.45 0.42\n"
#define L_AERO_2     "0.2 2.5 0.19 17.5 1.6 1.25 -50.5 -2.75 0.9 5.5 0.45 0.42\n"
#define L_MASS_TABLE "table mass 2\n"
#define L_MASS_HEAD  "t_s thrust_n mass_kg x_cg_m ixx_kgm2 iyy_kgm2\n"
#define L_MASS_0                                                           \
    "0.0 289.25 5.111433680449046 1.180339136371156 1.193222864107719e-2 " \
    "1.3124694044679683\n"
#define L_MASS_1                                                  \
    "0.5 63.4451807228912 4.3644336804490464 1.1115923785787738 " \
    "0.011659947141077188 1.1677247721041712\n"
#define L_END "end\n"

static const char VALID[] = L_MAGIC L_NAME L_SCALARS_1 L_LENGTH L_RAIL L_SCALARS_2 L_AERO_TABLE L_AERO_HEAD
    L_AERO_0 L_AERO_1 L_END L_MASS_TABLE L_MASS_HEAD L_MASS_0 L_MASS_1 L_END;

static const double AERO_WANT[2][AERO_NCOL] = {
    {0.0, 2.0, 0.1864, 17.427828073498095, 1.5793333333333333, 1.2162177827571694, -49.62006182171864,
     -2.6367184377663877, 0.8791021584813408, 5.25, 0.49763424383868243, 0.4640010258456028},
    {0.1, 2.5, 0.19, 17.5, 1.6, 1.25, -50.5, -2.75, 0.9, 5.5, 0.45, 0.42},
};
static const double MASS_WANT[2][MASS_NCOL] = {
    {0.0, 289.25, 5.111433680449046, 1.180339136371156, 1.193222864107719e-2, 1.3124694044679683},
    {0.5, 63.4451807228912, 4.3644336804490464, 1.1115923785787738, 0.011659947141077188, 1.1677247721041712},
};

_Static_assert(sizeof(aero_row_t) == AERO_NCOL * sizeof(double), "aero_row_t is 12 doubles");
_Static_assert(sizeof(mass_row_t) == MASS_NCOL * sizeof(double), "mass_row_t is 6 doubles");

static aero_model_t model;
static char text[8192];
static char err[256];

static void aero_cells(const aero_row_t *row, double out[AERO_NCOL]) { memcpy(out, row, sizeof *row); }

static void mass_cells(const mass_row_t *row, double out[MASS_NCOL]) { memcpy(out, row, sizeof *row); }

/* VALID with the first occurrence of from replaced by to, in text. */
static const char *mutate(const char *from, const char *to)
{
    const char *at = strstr(VALID, from);
    if (!at) {
        fprintf(stderr, "mutate: '%s' not in VALID\n", from);
        test_failures++;
        return VALID;
    }
    snprintf(text, sizeof text, "%.*s%s%s", (int)(at - VALID), VALID, to, at + strlen(from));
    return text;
}

static void check_rejected(const char *what, const char *input, int line)
{
    char prefix[32];
    snprintf(prefix, sizeof prefix, "line %d: ", line);
    err[0]        = '\0';
    const bool ok = aero_parse(input, &model, err, sizeof err);
    if (ok || strncmp(err, prefix, strlen(prefix)) != 0) {
        fprintf(stderr, "%s: expected rejection at line %d, got %s \"%s\"\n", what, line,
                ok ? "accepted" : "error", err);
        test_failures++;
    }
}

static void test_valid_file_parses_exactly(void)
{
    err[0] = '\0';
    CHECK(aero_parse(VALID, &model, err, sizeof err));
    CHECK(err[0] == '\0');
    CHECK(strcmp(model.name, "test-rocket") == 0);
    CHECK(model.ref_diameter_m == 0.102);
    CHECK(model.ref_area_m2 == 0.00817128249198705);
    CHECK(model.length_m == 1.7000000000000002);
    CHECK(model.rail_length_m == 3.0);
    CHECK(model.site_altitude_m == 120.5);
    CHECK(model.canard_max_deflection_deg == 15.0);
    CHECK(model.canard_stall_deg == 12.5);
    CHECK(model.canard_x_cp_m == 0.5077272727272727);
    CHECK(model.canard_mac_radius_m == 0.07372727272727272);
    CHECK(model.n_aero == 2);
    CHECK(model.n_mass == 2);
    for (size_t i = 0; i < 2; i++) {
        double got[AERO_NCOL];
        aero_cells(&model.aero[i], got);
        for (size_t j = 0; j < AERO_NCOL; j++) CHECK_NEAR(got[j], AERO_WANT[i][j], 0.0);
        double got_mass[MASS_NCOL];
        mass_cells(&model.mass[i], got_mass);
        for (size_t j = 0; j < MASS_NCOL; j++) CHECK_NEAR(got_mass[j], MASS_WANT[i][j], 0.0);
    }
}

static void test_name_length_limit(void)
{
    char name[80];
    memset(name, 'n', sizeof name);
    snprintf(name + 63, sizeof name - 63, "\n");
    char line[96];
    snprintf(line, sizeof line, "name %s", name);
    CHECK(aero_parse(mutate(L_NAME, line), &model, err, sizeof err));
    CHECK(strlen(model.name) == 63);
    snprintf(line, sizeof line, "name n%s", name);
    check_rejected("64-character name", mutate(L_NAME, line), 2);
}

static void test_rejections(void)
{
    static const struct
    {
        const char *what, *from, *to;
        int line;
    } cases[] = {
        {"magic", L_MAGIC, "acs5_aerx 2\n", 1},
        {"version 1", L_MAGIC, "acs5_aero 1\n", 1},
        {"version 2", L_MAGIC, "acs5_aero 2\n", 1},
        {"version 4", L_MAGIC, "acs5_aero 4\n", 1},
        {"missing key", L_LENGTH, "", 5},
        {"keys out of order", L_LENGTH L_RAIL, L_RAIL L_LENGTH, 5},
        {"double space", "ref_area_m2 ", "ref_area_m2  ", 4},
        {"trailing space", "site_altitude_m 120.5\n", "site_altitude_m 120.5 \n", 7},
        {"blank line", "ref_diameter_m 0.102\n", "ref_diameter_m 0.102\n\n", 4},
        {"decimal comma in scalar", "canard_stall_deg 12.5", "canard_stall_deg 12,5", 9},
        {"decimal comma in cell", L_AERO_1, "0,1 2.5 0.19 17.5 1.6 1.25 -50.5 -2.75 0.9 5.5 0.45 0.42\n", 15},
        {"nan", "site_altitude_m 120.5", "site_altitude_m nan", 7},
        {"inf", L_RAIL, "rail_length_m inf\n", 6},
        {"overflow to inf", " 17.5 ", " 1e999 ", 15},
        {"table of 1 row", L_AERO_TABLE L_AERO_HEAD L_AERO_0 L_AERO_1, "table aero 1\n" L_AERO_HEAD L_AERO_0,
         12},
        {"first column not from 0", L_MASS_0, "0.01 289.25 5.1 1.18 0.0119 1.31\n", 19},
        {"first column not increasing", L_AERO_TABLE L_AERO_HEAD L_AERO_0 L_AERO_1,
         "table aero 3\n" L_AERO_HEAD L_AERO_0 L_AERO_1 L_AERO_1, 16},
        {"fewer rows than declared", L_AERO_TABLE, "table aero 3\n", 16},
        {"more rows than declared", L_AERO_1, L_AERO_1 L_AERO_2, 16},
        {"more rows than capacity", L_AERO_TABLE, "table aero 257\n", 12},
        {"row count not a number", L_AERO_TABLE, "table aero -2\n", 12},
        {"wrong table keyword", L_MASS_TABLE, "table masses 2\n", 17},
        {"header columns swapped", "cd_off cd_on\n", "cd_on cd_off\n", 13},
        {"header column missing", L_MASS_HEAD, "t_s thrust_n mass_kg x_cg_m ixx_kgm2\n", 18},
        {"name with DEL", L_NAME, "name test\x7frocket\n", 2},
        {"name with non-ASCII byte", L_NAME, "name test\xc3\xa9\n", 2},
        {"name with space", L_NAME, "name test rocket\n", 2},
        {"CRLF line ending", L_NAME, "name test\r\n", 2},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++)
        check_rejected(cases[i].what, mutate(cases[i].from, cases[i].to), cases[i].line);

    snprintf(text, sizeof text, "%sx\n", VALID);
    check_rejected("content after the last end", text, 22);
    snprintf(text, sizeof text, "%.*s", (int)strlen(VALID) - 1, VALID);
    check_rejected("no newline at end", text, 21);
    check_rejected("truncated", L_MAGIC L_NAME, 3);
    check_rejected("empty", "", 1);
}

static void test_error_buffer_bounds(void)
{
    CHECK(!aero_parse("", &model, NULL, 0));
    char small[8];
    memset(small, 'x', sizeof small);
    CHECK(!aero_parse("", &model, small, sizeof small));
    CHECK(strcmp(small, "line 1:") == 0);
}

static void test_load_missing_file_fails(void)
{
    err[0] = '\0';
    CHECK(!aero_load("/nonexistent/acs5.aero", &model, err, sizeof err));
    CHECK(err[0] != '\0');
}

static void test_at_mach(void)
{
    CHECK(aero_parse(VALID, &model, err, sizeof err));
    aero_row_t row;
    double got[AERO_NCOL];

    CHECK(aero_at_mach(&model, 0.05, &row));
    aero_cells(&row, got);
    for (size_t j = 0; j < AERO_NCOL; j++)
        CHECK_NEAR(got[j], 0.5 * (AERO_WANT[0][j] + AERO_WANT[1][j]), 1e-12);

    CHECK(aero_at_mach(&model, 0.0, &row));
    aero_cells(&row, got);
    for (size_t j = 0; j < AERO_NCOL; j++) CHECK_NEAR(got[j], AERO_WANT[0][j], 0.0);

    CHECK(aero_at_mach(&model, 0.1, &row));
    aero_cells(&row, got);
    for (size_t j = 0; j < AERO_NCOL; j++) CHECK_NEAR(got[j], AERO_WANT[1][j], 0.0);

    CHECK(!aero_at_mach(&model, nextafter(0.1, 1.0), &row));
    CHECK(!aero_at_mach(&model, -1e-12, &row));
    CHECK(!aero_at_mach(&model, NAN, &row));
}

static void test_mass_at(void)
{
    CHECK(aero_parse(VALID, &model, err, sizeof err));
    double got[MASS_NCOL];

    mass_row_t row = aero_mass_at(&model, 0.25);
    mass_cells(&row, got);
    for (size_t j = 0; j < MASS_NCOL; j++)
        CHECK_NEAR(got[j], 0.5 * (MASS_WANT[0][j] + MASS_WANT[1][j]), 1e-12);

    row = aero_mass_at(&model, 0.5);
    mass_cells(&row, got);
    for (size_t j = 0; j < MASS_NCOL; j++) CHECK_NEAR(got[j], MASS_WANT[1][j], 0.0);

    row = aero_mass_at(&model, 1.0);
    mass_cells(&row, got);
    CHECK(row.t_s == 1.0);
    CHECK(row.thrust_n == 0.0);
    for (size_t j = 2; j < MASS_NCOL; j++) CHECK_NEAR(got[j], MASS_WANT[1][j], 0.0);

    row = aero_mass_at(&model, -1.0);
    mass_cells(&row, got);
    CHECK(row.t_s == -1.0);
    CHECK(row.thrust_n == 0.0);
    for (size_t j = 2; j < MASS_NCOL; j++) CHECK_NEAR(got[j], MASS_WANT[0][j], 0.0);
}

static void test_mass_at_nan_is_nan(void)
{
    CHECK(aero_parse(VALID, &model, err, sizeof err));
    const mass_row_t row = aero_mass_at(&model, NAN);
    CHECK(isnan(row.mass_kg));
    CHECK(isnan(row.iyy_kgm2));
}

/* Interpolation in every segment of a 5-row table, where the binary search takes more than one step. */
static void test_at_mach_many_rows(void)
{
    CHECK(aero_parse(VALID, &model, err, sizeof err));
    model.n_aero = 5;
    for (size_t i = 0; i < model.n_aero; i++)
        model.aero[i] = (aero_row_t){.mach = 0.1 * (double)(i * i), .cd_off = (double)i};
    for (size_t i = 0; i + 1 < model.n_aero; i++) {
        aero_row_t row;
        const double mid = 0.5 * (model.aero[i].mach + model.aero[i + 1].mach);
        CHECK(aero_at_mach(&model, mid, &row));
        CHECK_NEAR(row.cd_off, (double)i + 0.5, 1e-12);
    }
}

static void test_load_rejects_nul_byte(void)
{
    char path[]  = "/tmp/acs5_aero_nul_XXXXXX";
    const int fd = mkstemp(path);
    CHECK(fd >= 0);
    if (fd < 0) return;
    FILE *f = fdopen(fd, "wb");
    fwrite(VALID, 1, 40, f);
    fputc('\0', f);
    fputs(VALID + 40, f);
    fclose(f);
    err[0] = '\0';
    CHECK(!aero_load(path, &model, err, sizeof err));
    CHECK(strstr(err, "byte 0x00") != NULL);
    remove(path);
}

static int load(const char *path)
{
    err[0]        = '\0';
    const bool ok = aero_load(path, &model, err, sizeof err);
    if (!ok) fprintf(stderr, "%s: %s\n", path, err);
    CHECK(ok);
    CHECK(model.n_aero == 17);
    CHECK(model.n_mass >= 2);
    return test_report("aero_file load");
}

int main(int argc, char **argv)
{
    if (argc == 3 && strcmp(argv[1], "load") == 0) return load(argv[2]);
    test_valid_file_parses_exactly();
    test_name_length_limit();
    test_rejections();
    test_error_buffer_bounds();
    test_load_missing_file_fails();
    test_at_mach();
    test_mass_at();
    test_mass_at_nan_is_nan();
    test_at_mach_many_rows();
    test_load_rejects_nul_byte();
    return test_report("aero_file");
}
