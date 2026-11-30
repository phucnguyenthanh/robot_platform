/**
 * @file tc.h
 * @brief Minimal test framework with test case IDs (TC-xxx-nnn), exports JSON results
 *        so tools/run_tests.py can generate the test report.
 */
#ifndef TC_H
#define TC_H

#include <math.h>
#include <stddef.h>
#include <stdio.h>

typedef struct {
    const char *id;    /**< Test case ID, matches docs/test/test_cases.md */
    const char *title; /**< Short description */
    void (*fn)(void);
} tc_entry_t;

extern int tc_checks_pass;
void tc_record_fail(const char *file, int line, const char *msg);

#define CHECK(c)                                     \
    do {                                             \
        if (c) {                                     \
            tc_checks_pass++;                        \
        } else {                                     \
            tc_record_fail(__FILE__, __LINE__, #c);  \
        }                                            \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                                             \
    do {                                                                                  \
        double _a = (double)(a), _b = (double)(b);                                        \
        if (fabs(_a - _b) <= (double)(eps)) {                                             \
            tc_checks_pass++;                                                             \
        } else {                                                                          \
            char _m[256];                                                                 \
            snprintf(_m, sizeof _m, "%s = %.6f, expected %.6f (±%g)", #a, _a, _b,          \
                     (double)(eps));                                                      \
            tc_record_fail(__FILE__, __LINE__, _m);                                       \
        }                                                                                 \
    } while (0)

/* Test case list of each file */
extern const tc_entry_t tc_protocol[];
extern const size_t tc_protocol_n;
extern const tc_entry_t tc_config_comm[];
extern const size_t tc_config_comm_n;
extern const tc_entry_t tc_control_safety[];
extern const size_t tc_control_safety_n;
extern const tc_entry_t tc_drivers[];
extern const size_t tc_drivers_n;
extern const tc_entry_t tc_profiles[];
extern const size_t tc_profiles_n;

/** Write frame vectors for comparison with the Python library (test_protocol.c). */
void tc_write_vectors(const char *path);

#endif /* TC_H */
