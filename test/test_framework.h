//==============================================================================
// File Name: test_framework.h
// Description: Minimalist, zero-dependency unit test runner and assertion
//              macros for host-side firmware verification.
//==============================================================================

#ifndef TEST_FRAMEWORK_H_
#define TEST_FRAMEWORK_H_

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>

extern int tests_run;
extern int tests_passed;
extern int tests_failed;

#define TEST_SUITE_START(name) \
    printf("\n=== Running Test Suite: %s ===\n", name)

#define TEST_CASE(name) \
    printf("  [RUN ] %s ... ", name); \
    tests_run++; \
    int _tc_failed = 0

#define TEST_PASS() \
    do { \
        if (!_tc_failed) { \
            tests_passed++; \
            printf("\033[32mPASS\033[0m\n"); \
        } \
    } while (0)

#define TEST_FAIL(msg) \
    do { \
        _tc_failed = 1; \
        tests_failed++; \
        printf("\033[31mFAIL\033[0m\n    Line %d: %s\n", __LINE__, msg); \
    } while (0)

#define ASSERT_TRUE(cond) \
    do { \
        if (!(cond)) { \
            TEST_FAIL("Assertion failed: " #cond); \
            return; \
        } \
    } while (0)

#define ASSERT_FALSE(cond) \
    do { \
        if (cond) { \
            TEST_FAIL("Assertion failed: NOT " #cond); \
            return; \
        } \
    } while (0)

#define ASSERT_EQ(actual, expected) \
    do { \
        long long _act = (long long)(actual); \
        long long _exp = (long long)(expected); \
        if (_act != _exp) { \
            printf("\033[31mFAIL\033[0m\n    Line %d: Expected %s (%lld) == %lld, got %lld\n", \
                   __LINE__, #actual, _act, _exp, _act); \
            _tc_failed = 1; \
            tests_failed++; \
            return; \
        } \
    } while (0)

#define ASSERT_NEAR(actual, expected, tolerance) \
    do { \
        long long _diff = (long long)(actual) - (long long)(expected); \
        if (_diff < 0) _diff = -_diff; \
        if (_diff > (long long)(tolerance)) { \
            printf("\033[31mFAIL\033[0m\n    Line %d: Expected %s (%lld) within +/- %lld of %lld, diff=%lld\n", \
                   __LINE__, #actual, (long long)(actual), (long long)(tolerance), (long long)(expected), _diff); \
            _tc_failed = 1; \
            tests_failed++; \
            return; \
        } \
    } while (0)

#endif /* TEST_FRAMEWORK_H_ */
