/* Line reader for the simulator's strict text formats: ASCII, LF, fields separated by single spaces. */
#pragma once
#include <stdbool.h>
#include <stddef.h>

typedef struct
{
    const char *s;
    size_t n;
} kv_field_t;

typedef struct
{
    const char *p, *end;
    size_t line; /* number of the line last read */
    char *err;
    size_t err_len;
} kv_reader_t;

/* printf arguments for "%.*s": the field, cut to 40 characters. */
#define KV_SHOWN(f) (int)((f).n < 40 ? (f).n : 40), (f).s

/* Reader over text[0, len), errors written to err as "line N: <reason>". */
kv_reader_t kv_reader(const char *text, size_t len, char *err, size_t err_len);

/* Writes "line N: " and the formatted reason to the reader's err; returns false. */
bool kv_fail(kv_reader_t *r, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/* Rejects NUL, CR and non-ASCII bytes and a missing final newline. */
bool kv_check_text(kv_reader_t *r);

/* Reads the first line as "<magic> <version>"; what names the file kind in errors. */
bool kv_header(kv_reader_t *r, const char *magic, unsigned version, const char *what);

bool kv_at_end(const kv_reader_t *r);

/* Reads the next line as exactly count non-empty fields; what names the expected line in errors. */
bool kv_next_fields(kv_reader_t *r, kv_field_t *f, size_t count, const char *what);

/* Reads the next line as "key <value>" with the given key. */
bool kv_key_line(kv_reader_t *r, kv_field_t *f, const char *key);

bool kv_field_is(kv_field_t f, const char *s);

/* NULL when f is a finite decimal real, stored in *v; otherwise the reason it is not. */
const char *kv_parse_real(kv_field_t f, double *v);

/* True when f is an unsigned decimal; values above max are stored as max + 1. */
bool kv_parse_count(kv_field_t f, size_t max, size_t *out);

/* Reads the whole file at path into a NUL-terminated buffer the caller frees; NULL with err set on failure. */
char *kv_read_file(const char *path, size_t *len, char *err, size_t err_len);
