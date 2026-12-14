#include "kv_text.h"

#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

kv_reader_t kv_reader(const char *text, size_t len, char *err, size_t err_len)
{
    return (kv_reader_t){text, text + len, 0, err, err_len};
}

bool kv_fail(kv_reader_t *r, const char *fmt, ...)
{
    if (r->err_len == 0) return false;
    const int n = snprintf(r->err, r->err_len, "line %zu: ", r->line);
    if (n > 0 && (size_t)n < r->err_len) {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(r->err + n, r->err_len - (size_t)n, fmt, ap);
        va_end(ap);
    }
    return false;
}

bool kv_check_text(kv_reader_t *r)
{
    r->line = 1;
    for (const char *c = r->p; c < r->end; c++) {
        const unsigned char b = (unsigned char)*c;
        if (b == '\n')
            r->line++;
        else if (b == '\r')
            return kv_fail(r, "CR byte (CRLF line ending) is not allowed");
        else if (b == 0 || b > 0x7F)
            return kv_fail(r, "byte 0x%02X is not allowed", b);
    }
    if (r->p == r->end || r->end[-1] != '\n') return kv_fail(r, "missing newline at end of file");
    r->line = 0;
    return true;
}

bool kv_header(kv_reader_t *r, const char *magic, unsigned version, const char *what)
{
    kv_field_t f[2];
    char line[64];
    snprintf(line, sizeof line, "'%s <version>'", magic);
    if (!kv_check_text(r) || !kv_next_fields(r, f, 2, line)) return false;
    if (!kv_field_is(f[0], magic))
        return kv_fail(r, "not a %s file (starts with '%.*s')", what, KV_SHOWN(f[0]));
    size_t v;
    if (!kv_parse_count(f[1], version, &v) || v != version)
        return kv_fail(r, "unsupported format version '%.*s', expected %u", KV_SHOWN(f[1]), version);
    return true;
}

bool kv_at_end(const kv_reader_t *r) { return r->p == r->end; }

bool kv_next_fields(kv_reader_t *r, kv_field_t *f, size_t count, const char *what)
{
    r->line++;
    if (r->p == r->end) return kv_fail(r, "unexpected end of file, expected %s", what);
    const char *eol       = memchr(r->p, '\n', (size_t)(r->end - r->p));
    const kv_field_t line = {r->p, (size_t)(eol - r->p)};
    r->p                  = eol + 1;

    size_t k      = 0;
    const char *s = line.s;
    for (;;) {
        const char *e = memchr(s, ' ', (size_t)(eol - s));
        if (!e) e = eol;
        if (e == s || k == count) return kv_fail(r, "expected %s, got '%.*s'", what, KV_SHOWN(line));
        f[k++] = (kv_field_t){s, (size_t)(e - s)};
        if (e == eol) break;
        s = e + 1;
    }
    if (k != count) return kv_fail(r, "expected %s, got '%.*s'", what, KV_SHOWN(line));
    return true;
}

bool kv_key_line(kv_reader_t *r, kv_field_t *f, const char *key)
{
    char what[64];
    snprintf(what, sizeof what, "'%s <value>'", key);
    if (!kv_next_fields(r, f, 2, what)) return false;
    if (!kv_field_is(f[0], key)) return kv_fail(r, "expected key '%s', got '%.*s'", key, KV_SHOWN(f[0]));
    return true;
}

bool kv_field_is(kv_field_t f, const char *s) { return f.n == strlen(s) && memcmp(f.s, s, f.n) == 0; }

/* Matches [-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)? over the whole field. */
static bool is_real(kv_field_t f)
{
    size_t i = 0, digits = 0;
    if (i < f.n && (f.s[i] == '+' || f.s[i] == '-')) i++;
    for (; i < f.n && f.s[i] >= '0' && f.s[i] <= '9'; i++) digits++;
    if (i < f.n && f.s[i] == '.')
        for (i++; i < f.n && f.s[i] >= '0' && f.s[i] <= '9'; i++) digits++;
    if (digits == 0) return false;
    if (i < f.n && (f.s[i] == 'e' || f.s[i] == 'E')) {
        i++;
        if (i < f.n && (f.s[i] == '+' || f.s[i] == '-')) i++;
        size_t exp_digits = 0;
        for (; i < f.n && f.s[i] >= '0' && f.s[i] <= '9'; i++) exp_digits++;
        if (exp_digits == 0) return false;
    }
    return i == f.n;
}

const char *kv_parse_real(kv_field_t f, double *v)
{
    char *end = NULL;
    if (is_real(f)) *v = strtod(f.s, &end);
    if (end != f.s + f.n) return "is not a decimal number";
    if (!isfinite(*v)) return "is not finite";
    return NULL;
}

bool kv_parse_count(kv_field_t f, size_t max, size_t *out)
{
    size_t v = 0;
    for (size_t i = 0; i < f.n; i++) {
        if (f.s[i] < '0' || f.s[i] > '9') return false;
        if (v <= max) v = v * 10 + (size_t)(f.s[i] - '0');
    }
    *out = v > max ? max + 1 : v;
    return true;
}

char *kv_read_file(const char *path, size_t *len, char *err, size_t err_len)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        snprintf(err, err_len, "cannot open: %s", strerror(errno));
        return NULL;
    }
    char *text = NULL;
    long size  = -1;
    if (fseek(f, 0, SEEK_END) == 0) size = ftell(f);
    if (size >= 0 && fseek(f, 0, SEEK_SET) == 0) text = malloc((size_t)size + 1);
    const bool read = text && fread(text, 1, (size_t)size, f) == (size_t)size;
    fclose(f);
    if (!read) {
        free(text);
        snprintf(err, err_len, "cannot read the file");
        return NULL;
    }
    text[size] = '\0';
    *len       = (size_t)size;
    return text;
}
