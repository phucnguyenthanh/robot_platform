/**
 * @file rc_robot.h
 * @brief Data-driven robot description: joints, actuators, sensors, profile.
 *
 * Core idea: a new robot = one configuration file (rc_robot_desc_t),
 * not a firmware rewrite. See examples/hexapod and examples/diffdrive.
 */
#ifndef RC_ROBOT_H
#define RC_ROBOT_H

#include "rc_config.h"
#include "rc_device.h"
#include "rc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Description of one joint (lives in flash). */
typedef struct {
    const char *name;         /**< Display name, e.g. "L1_coxa", "wheel_left" */
    uint8_t actuator;         /**< Index into the actuators[] table */
    rc_cmd_mode_t mode;       /**< Default mode at startup */
    int8_t direction;         /**< +1 or -1: reverse direction (mirrored left/right mounting) */
    float offset;             /**< Offset: actuator_value = direction * joint + offset */
    float min_pos, max_pos;   /**< Joint position limits */
    float max_vel;            /**< Velocity limit (>0). In POSITION mode it is used for smoothing */
    float home;               /**< Position at power-up/enable (POSITION mode) */
} rc_joint_desc_t;

/** Runtime state of one joint (RAM). */
typedef struct {
    rc_cmd_mode_t mode;
    float target;           /**< Target set by the host or the profile */
    float setpoint;         /**< Target after position/rate limiting, actually sent to the actuator */
    rc_joint_state_t state; /**< Measured (or estimated) state */
    /** Calibration in use: starts from the descriptor's direction/offset, the host may replace it
     *  with SET_JOINT_CALIB (RAM only: a reset returns to the descriptor values). */
    float direction;        /**< +1 or -1 */
    float offset;           /**< actuator_value = direction * joint + offset */
} rc_joint_rt_t;

typedef struct rc_robot rc_robot_t;

/**
 * Profile = "robot-type plugin". Takes high-level commands (vehicle velocity, foot position...)
 * and turns them into per-joint targets. Every callback runs while the core HOLDS the lock,
 * so inside it only call rc_robot_*() functions, never rc_core_*().
 */
typedef struct {
    const char *name;
    /** Validate the configuration, initialise. May be NULL. */
    rc_err_t (*init)(rc_robot_t *r);
    /** Handle a PROFILE_CMD from the host. May be NULL (=> RC_ERR_UNSUPPORTED). */
    rc_err_t (*on_command)(rc_robot_t *r, uint8_t cmd_id, const uint8_t *data, size_t len);
    /** Called every control cycle while the robot is ENABLED (e.g. gait generation). May be NULL. */
    void (*update)(rc_robot_t *r, float dt);
    /** High-level safe stop (command loss, shutdown). May be NULL. */
    void (*on_stop)(rc_robot_t *r);
} rc_profile_t;

/** Behaviour when the host is silent longer than cmd_timeout_ms. */
typedef enum {
    RC_TIMEOUT_HOLD    = 0, /**< Hold position, velocity to 0, clears on a new command (suits legged robots) */
    RC_TIMEOUT_DISABLE = 1, /**< Cut power and enter FAULT, requires CLEAR_FAULT (suits fast vehicles) */
} rc_timeout_policy_t;

/** Description of the whole robot. Usually declared const in the configuration file. */
typedef struct {
    const char *name;
    uint16_t control_hz;   /**< Control loop frequency, e.g. 100-1000 */
    uint16_t telemetry_hz; /**< Rate of state reports to the host at startup (0 = off) */
    uint16_t cmd_timeout_ms; /**< 0 = no command-loss supervision */
    rc_timeout_policy_t timeout_policy;

    rc_actuator_t *actuators;
    uint8_t num_actuators;
    const rc_joint_desc_t *joints;
    uint8_t num_joints;
    rc_sensor_t *sensors;
    uint8_t num_sensors;

    const rc_profile_t *profile; /**< NULL = per-joint control only */
    const void *profile_cfg;
    void *profile_priv;

    int16_t estop_pin;     /**< Emergency stop button GPIO, -1 if none */
    bool estop_active_low; /**< true: level 0 = pressed (normally-closed button to GND) */
} rc_robot_desc_t;

typedef enum {
    RC_STATE_DISABLED = 0,
    RC_STATE_ENABLED  = 1,
    RC_STATE_FAULT    = 2,
} rc_state_t;

/** Fault flags (bitmask) sent in the STATUS message. */
enum {
    RC_FAULT_ESTOP_HW    = 1u << 0,
    RC_FAULT_ESTOP_SW    = 1u << 1,
    RC_FAULT_CMD_TIMEOUT = 1u << 2,
    RC_FAULT_DRIVER      = 1u << 3,
};

/** Robot runtime state. Declare a static variable; do not put it on a small stack. */
struct rc_robot {
    const rc_robot_desc_t *desc;
    rc_joint_rt_t joint[RC_MAX_JOINTS];
    rc_state_t state;
    uint16_t faults;
    bool timed_out;
    uint64_t last_cmd_us;

    /* Loop timing */
    uint64_t last_tick_us;
    uint64_t next_tick_us;
    uint64_t last_telemetry_us;
    uint16_t telemetry_hz;

    /* Communication. Buffers live here (not on the stack) so tasks need little stack. */
    uint8_t rx_buf[RC_MAX_FRAME];
    size_t rx_len;
    bool rx_overflow;
    uint8_t tx_payload[RC_MAX_PAYLOAD];
    uint8_t tx_frame[RC_MAX_FRAME];
    uint8_t tx_seq;
    uint32_t rx_frames_ok;
    uint32_t rx_frames_bad;
};

/* ---- API for profiles (called while holding the lock) -------------- */

/** Set a joint's target. If the mode changes, the setpoint is safely re-initialised. */
rc_err_t rc_robot_set_joint_target(rc_robot_t *r, uint8_t joint, rc_cmd_mode_t mode, float value);

/** Check whether a position is within the joint limits. */
bool rc_robot_joint_in_limits(const rc_robot_t *r, uint8_t joint, float position);

#ifdef __cplusplus
}
#endif

#endif /* RC_ROBOT_H */
