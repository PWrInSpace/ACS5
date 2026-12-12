/* Non-fatal host-test checks: report file:line and values, count failures, keep going. */
#pragma once

#include <math.h>
#include <stdio.h>

static int test_failures;

/* Counts a failure; true while it should still be printed, so a failing loop cannot flood. */
#define TEST_PRINT_MAX 20
static inline int test_fail_(void)
{
    if (++test_failures == TEST_PRINT_MAX + 1)
        fprintf(stderr, "further failures counted, not printed\n");
    return test_failures <= TEST_PRINT_MAX;
}

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond) && test_fail_())                                         \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n",                     \
                    __FILE__, __LINE__, #cond);                              \
    } while (0)

/* |actual - expected| <= tol; prints both values on failure. */
#define CHECK_NEAR(actual, expected, tol)                                    \
    do {                                                                     \
        const double a_ = (double)(actual), e_ = (double)(expected);         \
        const double t_ = (double)(tol);                                     \
        if (!(fabs(a_ - e_) <= t_) && test_fail_())                          \
            fprintf(stderr, "%s:%d: CHECK_NEAR failed: %s = %.9g, "          \
                    "expected %s = %.9g, tol %.3g\n", __FILE__, __LINE__,    \
                    #actual, a_, #expected, e_, t_);                         \
    } while (0)

/* actual < bound; prints both values on failure. */
#define CHECK_LT(actual, bound)                                              \
    do {                                                                     \
        const double a_ = (double)(actual), b_ = (double)(bound);            \
        if (!(a_ < b_) && test_fail_())                                      \
            fprintf(stderr, "%s:%d: CHECK_LT failed: %s = %.9g, "            \
                    "bound %s = %.9g\n", __FILE__, __LINE__,                \
                    #actual, a_, #bound, b_);                                \
    } while (0)

/* Exit status for main(): 0 when every check passed. */
static inline int test_report(const char *name)
{
    if (test_failures)
        fprintf(stderr, "%s: %d check(s) FAILED\n", name, test_failures);
    else
        printf("%s: OK\n", name);
    return test_failures ? 1 : 0;
}
