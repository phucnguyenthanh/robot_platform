/**
 * @file hexapod_config.c
 * @brief Configuration of a 6-legged spider robot with 18 servos. This is the ENTIRE robot-specific part.
 *
 * Leg order: 0=L1 (left front), 1=L2, 2=L3, 3=R1 (right front), 4=R2, 5=R3.
 * Joints of leg i: coxa = 3i, femur = 3i+1, tibia = 3i+2. Servo channels 0..17
 * (usually 2 PCA9685 boards: channels 0-15 and 16-17).
 *
 * CALIBRATION: re-measure *_LEN for your 3D print, then adjust each joint's offset
 * so that sending angle 0 puts the servo exactly at the kinematic model's zero position.
 */
#include "hexapod_config.h"

#include "rc/rc_drivers.h"
#include "rc/rc_profiles.h"

/* ---- Leg dimensions (m) ------------------------------------------- */
#define COXA_LEN  0.030f
#define FEMUR_LEN 0.060f
#define TIBIA_LEN 0.090f

#define HALF_PI 1.5707963f

/* ---- Servo ------------------------------------------------------- */
#define SERVO_CFG(ch) \
    { .pwm_ch = (ch), .min_us = 500, .max_us = 2500, .min_angle = -HALF_PI, .max_angle = HALF_PI }

static const rc_servo_pwm_cfg_t servo_cfg[18] = {
    SERVO_CFG(0),  SERVO_CFG(1),  SERVO_CFG(2),  SERVO_CFG(3),  SERVO_CFG(4),  SERVO_CFG(5),
    SERVO_CFG(6),  SERVO_CFG(7),  SERVO_CFG(8),  SERVO_CFG(9),  SERVO_CFG(10), SERVO_CFG(11),
    SERVO_CFG(12), SERVO_CFG(13), SERVO_CFG(14), SERVO_CFG(15), SERVO_CFG(16), SERVO_CFG(17),
};
static rc_servo_pwm_priv_t servo_priv[18];

#define SERVO(i) { &rc_servo_pwm_ops, &servo_cfg[i], &servo_priv[i] }
static rc_actuator_t actuators[18] = {
    SERVO(0),  SERVO(1),  SERVO(2),  SERVO(3),  SERVO(4),  SERVO(5),
    SERVO(6),  SERVO(7),  SERVO(8),  SERVO(9),  SERVO(10), SERVO(11),
    SERVO(12), SERVO(13), SERVO(14), SERVO(15), SERVO(16), SERVO(17),
};

/* ---- Joints -------------------------------------------------------
 * DIR = +1 for left legs, -1 for right legs (mirror-mounted servos).
 * Tibia: joint angle -pi/2 (folded square) corresponds to the servo centre => offset = DIR * pi/2.
 */
#define LEG_JOINTS(NAME, BASE, DIR)                                                           \
    { .name = NAME "_coxa", .actuator = (BASE) + 0, .mode = RC_MODE_POSITION,               \
      .direction = 1, .offset = 0.0f, .min_pos = -0.8f, .max_pos = 0.8f,                    \
      .max_vel = 3.0f, .home = 0.0f },                                                      \
    { .name = NAME "_femur", .actuator = (BASE) + 1, .mode = RC_MODE_POSITION,              \
      .direction = (DIR), .offset = 0.0f, .min_pos = -1.2f, .max_pos = 1.4f,                \
      .max_vel = 3.0f, .home = 0.3f },                                                      \
    { .name = NAME "_tibia", .actuator = (BASE) + 2, .mode = RC_MODE_POSITION,              \
      .direction = (DIR), .offset = (DIR) * HALF_PI, .min_pos = -2.6f, .max_pos = -0.3f,    \
      .max_vel = 3.0f, .home = -1.9f }

static const rc_joint_desc_t joints[18] = {
    LEG_JOINTS("L1", 0, 1),  LEG_JOINTS("L2", 3, 1),   LEG_JOINTS("L3", 6, 1),
    LEG_JOINTS("R1", 9, -1), LEG_JOINTS("R2", 12, -1), LEG_JOINTS("R3", 15, -1),
};

/* ---- Leg profile ---------------------------------------------------- */
#define LEG(i) { .coxa = 3 * (i), .femur = 3 * (i) + 1, .tibia = 3 * (i) + 2, \
                 .coxa_len = COXA_LEN, .femur_len = FEMUR_LEN, .tibia_len = TIBIA_LEN }
static const rc_leg_cfg_t legs[6] = { LEG(0), LEG(1), LEG(2), LEG(3), LEG(4), LEG(5) };
static const rc_legged_cfg_t legged_cfg = { .legs = legs, .num_legs = 6 };

/* ---- Sensors ------------------------------------------------------- */
/* 2S battery through a 1:4 divider into the 3.3 V ADC */
static const rc_sensor_adc_cfg_t battery_cfg = { .ch = 0, .scale = 3.3f * 4.0f, .offset = 0.0f };
/* 6 ground-contact switches on the feet, pulled to GND on contact */
static const uint8_t foot_pins[6] = { 0, 1, 2, 3, 4, 5 }; /* GPIO logic 0..5 */
static const rc_sensor_gpio_cfg_t foot_cfg = { .pins = foot_pins, .count = 6, .active_low = true };

static rc_sensor_t sensors[2] = {
    { .name = "battery_v", .ops = &rc_sensor_adc_ops, .cfg = &battery_cfg, .priv = NULL },
    { .name = "foot_contact", .ops = &rc_sensor_gpio_ops, .cfg = &foot_cfg, .priv = NULL },
};

/* ---- Robot ----------------------------------------------------------- */
const rc_robot_desc_t hexapod_desc = {
    .name = "hexapod",
    .control_hz = 50,       /* RC servos only accept 50 Hz pulses, running faster gains nothing */
    .telemetry_hz = 10,
    .cmd_timeout_ms = 500,
    .timeout_policy = RC_TIMEOUT_HOLD, /* on command loss stand still; going limp would make it collapse */
    .actuators = actuators,
    .num_actuators = 18,
    .joints = joints,
    .num_joints = 18,
    .sensors = sensors,
    .num_sensors = 2,
    .profile = &rc_profile_legged,
    .profile_cfg = &legged_cfg,
    .profile_priv = NULL,
    .estop_pin = -1, /* set the pin number if there is an emergency stop button */
    .estop_active_low = true,
};
