/**
 * @file rc_drivers.h
 * @brief Built-in drivers. Each driver = 1 ops table + 1 cfg struct + 1 priv struct.
 *
 * Declaring an actuator:
 *     static const rc_servo_pwm_cfg_t s0_cfg = { .pwm_ch = 0, ... };
 *     static rc_servo_pwm_priv_t      s0_priv;
 *     rc_actuator_t a = { &rc_servo_pwm_ops, &s0_cfg, &s0_priv };
 */
#ifndef RC_DRIVERS_H
#define RC_DRIVERS_H

#include "rc_device.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RC_NO_PIN 0xFFu

/* ------------------------------------------------------------------ */
/* RC servo (SG90, MG996R, DS3218...) - open loop, POSITION mode only  */
/* ------------------------------------------------------------------ */
typedef struct {
    uint8_t pwm_ch;
    uint16_t min_us;   /**< Pulse width at min_angle, e.g. 500 */
    uint16_t max_us;   /**< Pulse width at max_angle, e.g. 2500 */
    float min_angle;   /**< rad, e.g. -RC_PI/2 */
    float max_angle;   /**< rad, e.g. +RC_PI/2 */
} rc_servo_pwm_cfg_t;

typedef struct {
    float last;
    bool enabled;
} rc_servo_pwm_priv_t;

extern const rc_actuator_ops_t rc_servo_pwm_ops;

/* ------------------------------------------------------------------ */
/* DC motor + H-bridge (TB6612, L298N, DRV8833...) + optional encoder  */
/*   - With encoder: POSITION (P), VELOCITY (PI), EFFORT               */
/*   - Without encoder: open-loop VELOCITY (duty = v / max_vel), EFFORT */
/* ------------------------------------------------------------------ */
typedef struct {
    uint8_t pwm_ch;
    uint8_t dir_pin;       /**< Direction pin (IN1) */
    uint8_t dir_pin2;      /**< Second direction pin (IN2) if the driver needs it, RC_NO_PIN otherwise */
    uint8_t enc_ch;        /**< Encoder channel, RC_NO_PIN if none */
    bool invert_encoder;
    float counts_per_unit; /**< Encoder counts per 1 rad at the output (gearbox included) */
    float max_vel;         /**< rad/s at 100% duty */
    float vel_kp, vel_ki;  /**< Velocity PI: error (rad/s) -> duty */
    float pos_kp;          /**< Position P: error (rad) -> target velocity (rad/s) */
    float vel_filter;      /**< 0..1, low-pass filter factor for measured velocity (0.3 is reasonable) */
} rc_dc_motor_cfg_t;

typedef struct {
    rc_cmd_mode_t mode;
    float target;
    float pos, vel, integ, duty;
    int32_t last_count;
    bool have_count;
    bool enabled;
} rc_dc_motor_priv_t;

extern const rc_actuator_ops_t rc_dc_motor_ops;          /**< requires an encoder */
extern const rc_actuator_ops_t rc_dc_motor_openloop_ops; /**< no encoder */

/* ------------------------------------------------------------------ */
/* ADC sensor: value = adc(0..1) * scale + offset                      */
/* (e.g. battery via a voltage divider: scale = 3.3 * divider_ratio)   */
/* ------------------------------------------------------------------ */
typedef struct {
    uint8_t ch;
    float scale;
    float offset;
} rc_sensor_adc_cfg_t;

extern const rc_sensor_ops_t rc_sensor_adc_ops;

/* ------------------------------------------------------------------ */
/* Digital GPIO sensor: foot contact switch, bumper, limit switch      */
/* ------------------------------------------------------------------ */
typedef struct {
    const uint8_t *pins;
    uint8_t count;
    bool active_low;
} rc_sensor_gpio_cfg_t;

extern const rc_sensor_ops_t rc_sensor_gpio_ops;

#ifdef __cplusplus
}
#endif

#endif /* RC_DRIVERS_H */
