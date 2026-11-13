/*
 * test.h - the smallest test harness that does the job. Host builds only.
 *
 * CHECK() records a failure and keeps going, so one run shows every broken
 * case. A test program returns test_result() from main().
 */
#ifndef TEST_H
#define TEST_H

#include <stdio.h>

static int test_checks;
static int test_failures;

#define CHECK(cond)                                                                                                                                                                                    \
    do {                                                                                                                                                                                               \
        test_checks++;                                                                                                                                                                                 \
        if (!(cond)) {                                                                                                                                                                                 \
            test_failures++;                                                                                                                                                                           \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                                                                                                                   \
        }                                                                                                                                                                                              \
    } while (0)

#define CHECK_EQ(a, b)                                                                                                                                                                                 \
    do {                                                                                                                                                                                               \
        long long test_a = (long long) (a);                                                                                                                                                            \
        long long test_b = (long long) (b);                                                                                                                                                            \
        test_checks++;                                                                                                                                                                                 \
        if (test_a != test_b) {                                                                                                                                                                        \
            test_failures++;                                                                                                                                                                           \
            printf("  FAIL %s:%d: %s == %s (got %lld, want %lld)\n", __FILE__, __LINE__, #a, #b, test_a, test_b);                                                                                      \
        }                                                                                                                                                                                              \
    } while (0)

static inline int
test_result(const char *name) {
    printf("%s: %d checks, %d failed\n", name, test_checks, test_failures);
    return test_failures == 0 ? 0 : 1;
}

#endif
