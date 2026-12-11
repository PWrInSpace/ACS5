#include "aero_file.h"

#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define AERO_FORMAT_VERSION 2
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
    const char *name;
    size_t offset;
} column_t;

#define COLUMN(type, field) {#field, offsetof(type, field)}

static const column_t SCALARS[] = {
    COLUMN(aero_model_t, ref_diameter_m),
    COLUMN(aero_model_t, ref_area_m2),
    COLUMN(aero_model_t, length_m),
    COLUMN(aero_model_t, rail_length_m),
    COLUMN(aero_model_t, site_altitude_m),
    COLUMN(aero_model_t, canard_max_deflection_deg),
    COLUMN(aero_model_t, canard_stall_deg),
    COLUMN(aero_model_t, canard_x_cp_m),
    COLUMN(aero_model_t, canard_mac_radius_m),
};

static const column_t AERO_COLUMNS[] = {
    COLUMN(aero_row_t, mach),
    COLUMN(aero_row_t, nose_cna),
    COLUMN(aero_row_t, nose_x_cp_m),
    COLUMN(aero_row_t, tail_cna),
    COLUMN(aero_row_t, tail_x_cp_m),
    COLUMN(aero_row_t, canard_fin_cna),
    COLUMN(aero_row_t, tail_clp),
    COLUMN(aero_row_t, canard_clp),
    COLUMN(aero_row_t, canard_roll_forcing),
    COLUMN(aero_row_t, cd_off),
    COLUMN(aero_row_t, cd_on),
};

static const column_t MASS_COLUMNS[] = {
    COLUMN(mass_row_t, t_s),
    COLUMN(mass_row_t, thrust_n),
    COLUMN(mass_row_t, mass_kg),
    COLUMN(mass_row_t, x_cg_m),
    COLUMN(mass_row_t, ixx_kgm2),
    COLUMN(mass_row_t, iyy_kgm2),
};

_Static_assert(COUNT(AERO_COLUMNS) * sizeof(double) == sizeof(aero_row_t),
               "every aero_row_t field is a column");
_Static_assert(COUNT(MASS_COLUMNS) * sizeof(double) == sizeof(mass_row_t),
               "every mass_row_t field is a column");
_Static_assert(COUNT(MASS_COLUMNS) <= COUNT(AERO_COLUMNS), "aero is the widest line");

#define MAX_FIELDS COUNT(AERO_COLUMNS)

typedef struct {
    const char *name;
    const column_t *columns;
    size_t n_columns, row_size;
} table_t;

static const table_t AERO_TABLE = {"aero", AERO_COLUMNS, COUNT(AERO_COLUMNS), sizeof(aero_row_t)};
static const table_t MASS_TABLE = {"mass", MASS_COLUMNS, COUNT(MASS_COLUMNS), sizeof(mass_row_t)};

typedef struct {
    const char *s;
    size_t n;
} field_t;

typedef struct {
    const char *p, *end;
    size_t line;
    char *err;
    size_t err_len;
} reader_t;

/* printf arguments for "%.*s": the field, cut to 40 characters. */
#define SHOWN(f) (int)((f).n < 40 ? (f).n : 40), (f).s

static double cell(const void *row, size_t offset)
{
    return *(const double *)((const char *)row + offset);
}

static void set_cell(void *row, size_t offset, double v)
{
    *(double *)((char *)row + offset) = v;
}

static bool __attribute__((format(printf, 2, 3))) fail(reader_t *r, const char *fmt, ...)
{
    if (r->err_len == 0)
        return false;
    const int n = snprintf(r->err, r->err_len, "line %zu: ", r->line);
    if (n > 0 && (size_t)n < r->err_len) {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(r->err + n, r->err_len - (size_t)n, fmt, ap);
        va_end(ap);
    }
    return false;
}

static bool field_is(field_t f, const char *s)
{
    return f.n == strlen(s) && memcmp(f.s, s, f.n) == 0;
}

/* Matches [-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)? over the whole field. */
static bool is_real(field_t f)
{
    size_t i = 0, digits = 0;
    if (i < f.n && (f.s[i] == '+' || f.s[i] == '-'))
        i++;
    for (; i < f.n && f.s[i] >= '0' && f.s[i] <= '9'; i++)
        digits++;
    if (i < f.n && f.s[i] == '.')
        for (i++; i < f.n && f.s[i] >= '0' && f.s[i] <= '9'; i++)
            digits++;
    if (digits == 0)
        return false;
    if (i < f.n && (f.s[i] == 'e' || f.s[i] == 'E')) {
        i++;
        if (i < f.n && (f.s[i] == '+' || f.s[i] == '-'))
            i++;
        size_t exp_digits = 0;
        for (; i < f.n && f.s[i] >= '0' && f.s[i] <= '9'; i++)
            exp_digits++;
        if (exp_digits == 0)
            return false;
    }
    return i == f.n;
}

/* NULL when f is a finite real, else the reason it is not. */
static const char *parse_real(field_t f, double *v)
{
    char *end = NULL;
    if (is_real(f))
        *v = strtod(f.s, &end);
    if (end != f.s + f.n)
        return "is not a decimal number";
    if (!isfinite(*v))
        return "is not finite";
    return NULL;
}

static bool parse_count(field_t f, size_t *out)
{
    size_t v = 0;
    for (size_t i = 0; i < f.n; i++) {
        if (f.s[i] < '0' || f.s[i] > '9')
            return false;
        /* Stops growing past AERO_MAX_ROWS: every larger count is rejected and must not overflow. */
        if (v <= AERO_MAX_ROWS)
            v = v * 10 + (size_t)(f.s[i] - '0');
    }
    *out = v;
    return true;
}

static bool check_text(reader_t *r)
{
    r->line = 1;
    for (const char *c = r->p; c < r->end; c++) {
        const unsigned char b = (unsigned char)*c;
        if (b == '\n')
            r->line++;
        else if (b == 0 || b > 0x7F)
            return fail(r, "byte 0x%02X is not allowed", b);
    }
    if (r->p == r->end || r->end[-1] != '\n')
        return fail(r, "missing newline at end of file");
    r->line = 0;
    return true;
}

/* Reads the next line as exactly count non-empty fields separated by single spaces. */
static bool next_fields(reader_t *r, field_t *f, size_t count, const char *what)
{
    r->line++;
    if (r->p == r->end)
        return fail(r, "unexpected end of file, expected %s", what);
    const char *eol = memchr(r->p, '\n', (size_t)(r->end - r->p));
    const field_t line = {r->p, (size_t)(eol - r->p)};
    r->p = eol + 1;

    size_t k = 0;
    const char *s = line.s;
    for (;;) {
        const char *e = memchr(s, ' ', (size_t)(eol - s));
        if (!e)
            e = eol;
        if (e == s || k == count)
            return fail(r, "expected %s, got '%.*s'", what, SHOWN(line));
        f[k++] = (field_t){s, (size_t)(e - s)};
        if (e == eol)
            break;
        s = e + 1;
    }
    if (k != count)
        return fail(r, "expected %s, got '%.*s'", what, SHOWN(line));
    return true;
}

static bool key_line(reader_t *r, field_t *f, const char *key)
{
    char what[64];
    snprintf(what, sizeof what, "'%s <value>'", key);
    if (!next_fields(r, f, 2, what))
        return false;
    if (!field_is(f[0], key))
        return fail(r, "expected key '%s', got '%.*s'", key, SHOWN(f[0]));
    return true;
}

static bool parse_table(reader_t *r, const table_t *t, void *rows, size_t *n_rows)
{
    field_t f[MAX_FIELDS];
    char what[80];

    snprintf(what, sizeof what, "'table %s <rows>'", t->name);
    if (!next_fields(r, f, 3, what))
        return false;
    if (!field_is(f[0], "table") || !field_is(f[1], t->name))
        return fail(r, "expected %s, got '%.*s %.*s'", what, SHOWN(f[0]), SHOWN(f[1]));
    size_t n;
    if (!parse_count(f[2], &n))
        return fail(r, "table %s row count: '%.*s' is not a non-negative integer",
                    t->name, SHOWN(f[2]));
    if (n < 2 || n > AERO_MAX_ROWS)
        return fail(r, "table %s: row count %.*s, expected 2 to %d",
                    t->name, SHOWN(f[2]), AERO_MAX_ROWS);

    snprintf(what, sizeof what, "%s header", t->name);
    if (!next_fields(r, f, t->n_columns, what))
        return false;
    for (size_t j = 0; j < t->n_columns; j++)
        if (!field_is(f[j], t->columns[j].name))
            return fail(r, "%s header: column %zu must be '%s', got '%.*s'",
                        t->name, j + 1, t->columns[j].name, SHOWN(f[j]));

    for (size_t i = 0; i < n; i++) {
        snprintf(what, sizeof what, "%s row %zu of %zu (%zu numbers)",
                 t->name, i + 1, n, t->n_columns);
        if (!next_fields(r, f, t->n_columns, what))
            return false;
        void *row = (char *)rows + i * t->row_size;
        for (size_t j = 0; j < t->n_columns; j++) {
            double v;
            const char *why = parse_real(f[j], &v);
            if (why)
                return fail(r, "%s.%s: '%.*s' %s", t->name, t->columns[j].name, SHOWN(f[j]), why);
            set_cell(row, t->columns[j].offset, v);
        }
        const size_t key = t->columns[0].offset;
        if (i == 0 ? cell(row, key) != 0.0
                   : !(cell(row, key) > cell((char *)row - t->row_size, key)))
            return fail(r, "%s.%s must start at 0.0 and increase strictly",
                        t->name, t->columns[0].name);
    }

    snprintf(what, sizeof what, "'end' after %zu %s rows", n, t->name);
    if (!next_fields(r, f, 1, what))
        return false;
    if (!field_is(f[0], "end"))
        return fail(r, "expected %s, got '%.*s'", what, SHOWN(f[0]));
    *n_rows = n;
    return true;
}

static bool parse(const char *text, size_t len, aero_model_t *m, char *err, size_t err_len)
{
    reader_t r = {text, text + len, 0, err, err_len};
    field_t f[MAX_FIELDS];

    if (!check_text(&r) || !next_fields(&r, f, 2, "'acs5_aero <version>'"))
        return false;
    if (!field_is(f[0], "acs5_aero"))
        return fail(&r, "not a .aero file (starts with '%.*s')", SHOWN(f[0]));
    size_t version;
    if (!parse_count(f[1], &version))
        return fail(&r, "format version: '%.*s' is not a non-negative integer", SHOWN(f[1]));
    if (version != AERO_FORMAT_VERSION)
        return fail(&r, "unsupported format version %.*s, expected %d",
                    SHOWN(f[1]), AERO_FORMAT_VERSION);

    if (!key_line(&r, f, "name"))
        return false;
    for (size_t i = 0; i < f[1].n; i++) {
        const unsigned char c = (unsigned char)f[1].s[i];
        if (c < 0x21 || c > 0x7E)
            return fail(&r, "name: '%.*s' is not printable ASCII", SHOWN(f[1]));
    }
    if (f[1].n >= sizeof m->name)
        return fail(&r, "name: longer than %zu characters", sizeof m->name - 1);
    memcpy(m->name, f[1].s, f[1].n);
    m->name[f[1].n] = '\0';

    for (size_t i = 0; i < COUNT(SCALARS); i++) {
        if (!key_line(&r, f, SCALARS[i].name))
            return false;
        double v;
        const char *why = parse_real(f[1], &v);
        if (why)
            return fail(&r, "%s: '%.*s' %s", SCALARS[i].name, SHOWN(f[1]), why);
        set_cell(m, SCALARS[i].offset, v);
    }

    if (!parse_table(&r, &AERO_TABLE, m->aero, &m->n_aero) ||
        !parse_table(&r, &MASS_TABLE, m->mass, &m->n_mass))
        return false;

    r.line++;
    if (r.p != r.end)
        return fail(&r, "content after the last table");
    return true;
}

bool aero_parse(const char *text, aero_model_t *m, char *err, size_t err_len)
{
    return parse(text, strlen(text), m, err, err_len);
}

bool aero_load(const char *path, aero_model_t *m, char *err, size_t err_len)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        snprintf(err, err_len, "cannot open: %s", strerror(errno));
        return false;
    }
    char *text = NULL;
    long size = -1;
    if (fseek(f, 0, SEEK_END) == 0)
        size = ftell(f);
    if (size >= 0 && fseek(f, 0, SEEK_SET) == 0)
        text = malloc((size_t)size + 1);
    const bool read = text && fread(text, 1, (size_t)size, f) == (size_t)size;
    fclose(f);

    bool ok = false;
    if (read)
        ok = parse(text, (size_t)size, m, err, err_len);
    else
        snprintf(err, err_len, "cannot read the file");
    free(text);
    return ok;
}

/* Index i of the rows (key in the first column) with key_i <= v <= key_i+1; needs key_0 <= v <= key_n-1. */
static size_t segment(const void *rows, size_t row_size, size_t n, double v)
{
    size_t lo = 0, hi = n - 1;
    while (hi - lo > 1) {
        const size_t mid = lo + (hi - lo) / 2;
        if (cell((const char *)rows + mid * row_size, 0) <= v)
            lo = mid;
        else
            hi = mid;
    }
    return lo;
}

static void lerp_row(const table_t *t, const void *a, const void *b, double f, void *out)
{
    for (size_t j = 0; j < t->n_columns; j++) {
        const size_t o = t->columns[j].offset;
        /* (1-f)*a + f*b is exact at both ends; a + f*(b-a) is not at f = 1. */
        set_cell(out, o, (1.0 - f) * cell(a, o) + f * cell(b, o));
    }
}

bool aero_at_mach(const aero_model_t *m, double mach, aero_row_t *out)
{
    if (!(mach >= 0.0 && mach <= m->aero[m->n_aero - 1].mach))
        return false;
    const aero_row_t *a = &m->aero[segment(m->aero, sizeof m->aero[0], m->n_aero, mach)];
    const aero_row_t *b = a + 1;
    lerp_row(&AERO_TABLE, a, b, (mach - a->mach) / (b->mach - a->mach), out);
    out->mach = mach;
    return true;
}

mass_row_t aero_mass_at(const aero_model_t *m, double t_s)
{
    const mass_row_t *first = &m->mass[0], *last = &m->mass[m->n_mass - 1];
    mass_row_t out;
    if (t_s < first->t_s || t_s > last->t_s) {
        out = t_s < first->t_s ? *first : *last;
        out.thrust_n = 0.0;
    } else {
        const mass_row_t *a = &m->mass[segment(m->mass, sizeof m->mass[0], m->n_mass, t_s)];
        const mass_row_t *b = a + 1;
        lerp_row(&MASS_TABLE, a, b, (t_s - a->t_s) / (b->t_s - a->t_s), &out);
    }
    out.t_s = t_s;
    return out;
}
