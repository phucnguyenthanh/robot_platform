/**
 * @file rc_device.h
 * @brief Common interface for actuators and sensors.
 *
 * This is the main extension point: to support a new kind of motor/sensor
 * (Dynamixel bus servo, BLDC motor over CAN, MPU6050 IMU...) you only need
 * to write a new ops table. The core and profiles need no changes.
 */
#ifndef RC_DEVICE_H
#define RC_DEVICE_H

#include "rc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Actuator                                                            */
/* ------------------------------------------------------------------ */

typedef struct rc_actuator rc_actuator_t;

#define RC_MODE_BIT(m) (1u << (m))

typedef struct {
    /** Supported modes, e.g. RC_MODE_BIT(RC_MODE_POSITION) | RC_MODE_BIT(RC_MODE_VELOCITY). */
    uint8_t modes;
    /** Initialise the hardware. Required. */
    rc_err_t (*init)(rc_actuator_t *a);
    /** Turn power on/off (servo: pulses on/off; DC: duty 0). Required. */
    rc_err_t (*enable)(rc_actuator_t *a, bool on);
    /**
     * Set the target value in actuator units (joint offset/direction already applied).
     * Return RC_ERR_UNSUPPORTED if the actuator does not support this mode. Required.
     */
    rc_err_t (*write)(rc_actuator_t *a, rc_cmd_mode_t mode, float value);
    /**
     * Internal update (read encoder, PID...) every control cycle. May be NULL.
     * Called EVEN WHILE the robot is disabled (so the measured position stays fresh);
     * in that case the driver must keep its output in a safe state (duty 0).
     */
    void (*update)(rc_actuator_t *a, float dt);
    /** Read the actual state. NULL = open-loop actuator (the core uses the setpoint as the estimate). */
    rc_err_t (*read)(rc_actuator_t *a, rc_joint_state_t *out);
} rc_actuator_ops_t;

struct rc_actuator {
    const rc_actuator_ops_t *ops;
    const void *cfg; /**< Constant configuration (in flash) - type depends on the driver */
    void *priv;      /**< Runtime state (in RAM) - type depends on the driver */
};

/* ------------------------------------------------------------------ */
/* Sensor                                                              */
/* ------------------------------------------------------------------ */

typedef struct rc_sensor rc_sensor_t;

typedef struct {
    /** Initialise. May be NULL. */
    rc_err_t (*init)(rc_sensor_t *s);
    /** Read up to max values into out[]. Returns the number of values written. Required. */
    uint8_t (*read)(rc_sensor_t *s, float *out, uint8_t max);
} rc_sensor_ops_t;

struct rc_sensor {
    const char *name;
    const rc_sensor_ops_t *ops;
    const void *cfg;
    void *priv;
};

#ifdef __cplusplus
}
#endif

#endif /* RC_DEVICE_H */
