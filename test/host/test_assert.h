/* Non-fatal host-test checks: report file:line and values, count failures, keep going. */
#pragma once

#include <math.h>
#include <stdio.h>

static int test_failures;

/* Counts a failure; true while it should still be printed, so a failing loop cannot flood. */
#define TEST_PRINT_MAX 20
static inline int test_fail_(void)
{
    if (++test_failures == TEST_PRINT_MAX + 1) fprintf(stderr, "further failures counted, not printed\n");
    return test_failures <= TEST_PRINT_MAX;
}

#define CHECK(cond)                                                                  \
    do {                                                                             \
        if (!(cond) && test_fail_())                                                 \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
    } while (0)

/* |actual - expected| <= tol; prints both values on failure. */
#define CHECK_NEAR(actual, expected, tol)                                \
    do {                                                                 \
        const double a_ = (double)(actual), e_ = (double)(expected);     \
        const double t_ = (double)(tol);                                 \
        if (!(fabs(a_ - e_) <= t_) && test_fail_())                      \
            fprintf(stderr,                                              \
                    "%s:%d: CHECK_NEAR failed: %s = %.9g, "              \
                    "expected %s = %.9g, tol %.3g\n",                    \
                    __FILE__, __LINE__, #actual, a_, #expected, e_, t_); \
    } while (0)

/* actual < bound; prints both values on failure. */
#define CHECK_LT(actual, bound)                                   \
    do {                                                          \
        const double a_ = (double)(actual), b_ = (double)(bound); \
        if (!(a_ < b_) && test_fail_())                           \
            fprintf(stderr,                                       \
                    "%s:%d: CHECK_LT failed: %s = %.9g, "         \
                    "bound %s = %.9g\n",                          \
                    __FILE__, __LINE__, #actual, a_, #bound, b_); \
    } while (0)

/* CHECK_NEAR on each of the n elements of two arrays; prints the first failing index. */
#define CHECK_ARRAY_NEAR(actual, expected, n, tol)                                       \
    do {                                                                                 \
        for (int i_ = 0; i_ < (int)(n); i_++) {                                          \
            const double a_ = (double)(actual)[i_], e_ = (double)(expected)[i_];         \
            const double t_ = (double)(tol);                                             \
            if (!(fabs(a_ - e_) <= t_)) {                                                \
                if (test_fail_())                                                        \
                    fprintf(stderr,                                                      \
                            "%s:%d: CHECK_ARRAY_NEAR failed: %s[%d] = %.9g, "            \
                            "expected %s[%d] = %.9g, tol %.3g\n",                        \
                            __FILE__, __LINE__, #actual, i_, a_, #expected, i_, e_, t_); \
                break;                                                                   \
            }                                                                            \
        }                                                                                \
    } while (0)

/* Largest |v[i]| over n elements. */
static inline float test_max_abs(const float *v, int n)
{
    float m = 0.0f;
    for (int i = 0; i < n; i++) m = fmaxf(m, fabsf(v[i]));
    return m;
}

/* Exit status for main(): 0 when every check passed. */
static inline int test_report(const char *name)
{
    if (test_failures)
        fprintf(stderr, "%s: %d check(s) FAILED\n", name, test_failures);
    else
        printf("%s: OK\n", name);
    return test_failures ? 1 : 0;
}
