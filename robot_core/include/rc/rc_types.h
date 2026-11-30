/**
 * @file rc_types.h
 * @brief Data types, error codes and utilities shared across robot_core.
 */
#ifndef RC_TYPES_H
#define RC_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Error codes. 0 = success, negative = error. Sent to the host as int8 in the ACK. */
typedef enum {
    RC_OK              = 0,
    RC_ERR_PARAM       = -1, /**< Bad parameter (index out of range, NULL, ...) */
    RC_ERR_RANGE       = -2, /**< Value outside the allowed range / unreachable */
    RC_ERR_STATE       = -3, /**< Not valid in the current state (e.g. in FAULT) */
    RC_ERR_HW          = -4, /**< Hardware error / HAL does not support it */
    RC_ERR_CRC         = -5, /**< Sai CRC khung tin */
    RC_ERR_FRAME       = -6, /**< Corrupt or oversized frame */
    RC_ERR_UNSUPPORTED = -7, /**< Feature/command not supported */
    RC_ERR_NOMEM       = -8, /**< Out of buffer space */
} rc_err_t;

/** Control mode of a joint. */
typedef enum {
    RC_MODE_POSITION = 0, /**< Position: rad (revolute joint) or m (prismatic joint) */
    RC_MODE_VELOCITY = 1, /**< Velocity: rad/s or m/s */
    RC_MODE_EFFORT   = 2, /**< Normalised effort -1..1 (e.g. signed PWM duty) */
    RC_MODE_COUNT
} rc_cmd_mode_t;

/** Measured (or estimated) state of a joint/actuator. */
typedef struct {
    float position;
    float velocity;
    float effort;
} rc_joint_state_t;

#define RC_ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))
#define RC_UNUSED(x)    ((void)(x))
#define RC_PI           3.14159265358979f

static inline float rc_clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float rc_absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

#ifdef __cplusplus
}
#endif

#endif /* RC_TYPES_H */
