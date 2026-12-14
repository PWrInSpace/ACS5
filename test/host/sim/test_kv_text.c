/* The line reader shared by the .aero and dispersion parsers: text rules, header, fields, numbers, files. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../test_assert.h"

#include "kv_text.h"

static char err[128];

static kv_reader_t reader(const char *text)
{
    err[0] = '\0';
    return kv_reader(text, strlen(text), err, sizeof err);
}

static kv_field_t field(const char *s) { return (kv_field_t){s, strlen(s)}; }

/* True when err starts with "line <line>: " and contains reason. */
static bool failed_with(int line, const char *reason)
{
    char prefix[32];
    snprintf(prefix, sizeof prefix, "line %d: ", line);
    return strncmp(err, prefix, strlen(prefix)) == 0 && strstr(err, reason) != NULL;
}

static void test_text_rules(void)
{
    kv_reader_t r = reader("a b\nc d\n");
    CHECK(kv_check_text(&r));
    r = reader("a b\r\n");
    CHECK(!kv_check_text(&r) && failed_with(1, "CRLF"));
    r = reader("a\nb\xc3\xa9\n");
    CHECK(!kv_check_text(&r) && failed_with(2, "byte 0xC3"));
    r = kv_reader("a\0b\n", 4, err, sizeof err);
    CHECK(!kv_check_text(&r) && failed_with(1, "byte 0x00"));
    r = reader("a b");
    CHECK(!kv_check_text(&r) && failed_with(1, "missing newline"));
    r = reader("");
    CHECK(!kv_check_text(&r) && failed_with(1, "missing newline"));
}

static void test_header(void)
{
    kv_reader_t r = reader("acs5_x 3\n");
    CHECK(kv_header(&r, "acs5_x", 3, "x") && kv_at_end(&r));
    r = reader("acs5_y 3\n");
    CHECK(!kv_header(&r, "acs5_x", 3, "x") && failed_with(1, "not a x file"));
    r = reader("acs5_x 2\n");
    CHECK(!kv_header(&r, "acs5_x", 3, "x") && failed_with(1, "unsupported format version '2', expected 3"));
    r = reader("acs5_x 30\n");
    CHECK(!kv_header(&r, "acs5_x", 3, "x") && failed_with(1, "unsupported format version"));
}

static void test_fields(void)
{
    kv_field_t f[3];
    kv_reader_t r = reader("a bc d\n");
    CHECK(kv_next_fields(&r, f, 3, "three") && kv_field_is(f[1], "bc") && kv_at_end(&r));
    static const char *const bad[] = {"a  b c\n", "a b c \n", "\n", "a b\n", "a b c d\n"};
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        r = reader(bad[i]);
        CHECK(!kv_next_fields(&r, f, 3, "three") && failed_with(1, "expected three"));
    }
    r = reader("");
    CHECK(!kv_next_fields(&r, f, 3, "three") && failed_with(1, "unexpected end of file"));
    r = reader("key 1\nother 2\n");
    CHECK(kv_key_line(&r, f, "key"));
    CHECK(!kv_key_line(&r, f, "key") && failed_with(2, "expected key 'key', got 'other'"));
}

static void test_parse_real(void)
{
    static const struct
    {
        const char *text;
        double want;
    } good[] = {{"1", 1.0}, {"-1.5", -1.5}, {"+.5", 0.5}, {"2.", 2.0}, {"1e3", 1e3}, {"1.5E-2", 0.015}};
    for (size_t i = 0; i < sizeof good / sizeof good[0]; i++) {
        double v = 0.0;
        CHECK(kv_parse_real(field(good[i].text), &v) == NULL);
        CHECK_NEAR(v, good[i].want, 0.0);
    }
    static const char *const not_decimal[] = {"1,5", "nan", "inf", "0x10", "e3", "1e", "+-1", ".", "1.5 "};
    for (size_t i = 0; i < sizeof not_decimal / sizeof not_decimal[0]; i++) {
        double v      = 0.0;
        const char *e = kv_parse_real(field(not_decimal[i]), &v);
        CHECK(e != NULL && strcmp(e, "is not a decimal number") == 0);
    }
    double v      = 0.0;
    const char *e = kv_parse_real(field("1e999"), &v);
    CHECK(e != NULL && strcmp(e, "is not finite") == 0);
}

static void test_parse_count(void)
{
    size_t n = 0;
    CHECK(kv_parse_count(field("42"), 100, &n) && n == 42);
    CHECK(kv_parse_count(field("100"), 100, &n) && n == 100);
    CHECK(kv_parse_count(field("101"), 100, &n) && n == 101);
    CHECK(kv_parse_count(field("99999999999999999999999"), 100, &n) && n == 101);
    CHECK(!kv_parse_count(field("-2"), 100, &n));
    CHECK(!kv_parse_count(field("1.0"), 100, &n));
}

static void test_error_buffer_bounds(void)
{
    kv_reader_t r = kv_reader("", 0, NULL, 0);
    CHECK(!kv_check_text(&r));
    char small[8];
    r = kv_reader("", 0, small, sizeof small);
    CHECK(!kv_check_text(&r) && strcmp(small, "line 1:") == 0);
}

static void test_read_file(void)
{
    size_t len = 0;
    err[0]     = '\0';
    CHECK(kv_read_file("/nonexistent/acs5.txt", &len, err, sizeof err) == NULL);
    CHECK(strstr(err, "cannot open") != NULL);

    const char *path = "test_kv_text_read_file.txt";
    FILE *f          = fopen(path, "w");
    CHECK(f != NULL);
    if (!f) return;
    fputs("abc\n", f);
    fclose(f);
    char *text = kv_read_file(path, &len, err, sizeof err);
    remove(path);
    CHECK(text != NULL && len == 4 && strcmp(text, "abc\n") == 0);
    free(text);
}

int main(void)
{
    test_text_rules();
    test_header();
    test_fields();
    test_parse_real();
    test_parse_count();
    test_error_buffer_bounds();
    test_read_file();
    return test_report("test_kv_text");
}
