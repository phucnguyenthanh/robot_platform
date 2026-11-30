/**
 * @file diffdrive_config.c
 * @brief 2-wheel differential drive: 2 geared DC motors with encoders, TB6612 driver.
 *
 * Same firmware as the hexapod: only this configuration file differs.
 */
#include "diffdrive_config.h"

#include "rc/rc_drivers.h"
#include "rc/rc_profiles.h"

/* Logical GPIO: 0,1 = IN1 left/right; 2,3 = IN2 left/right; 4,5 = bumpers; 6 = E-stop */

/* Encoder 11 pulses/rev x4 (both edges of both channels) x 30:1 gearbox = 1320 counts/wheel rev */
#define COUNTS_PER_RAD (1320.0f / (2.0f * 3.14159265f))

static const rc_dc_motor_cfg_t motor_cfg[2] = {
    { .pwm_ch = 0, .dir_pin = 0, .dir_pin2 = 2, .enc_ch = 0, .invert_encoder = false,
      .counts_per_unit = COUNTS_PER_RAD, .max_vel = 30.0f,
      .vel_kp = 0.02f, .vel_ki = 0.2f, .pos_kp = 5.0f, .vel_filter = 0.3f },
    { .pwm_ch = 1, .dir_pin = 1, .dir_pin2 = 3, .enc_ch = 1, .invert_encoder = false,
      .counts_per_unit = COUNTS_PER_RAD, .max_vel = 30.0f,
      .vel_kp = 0.02f, .vel_ki = 0.2f, .pos_kp = 5.0f, .vel_filter = 0.3f },
};
static rc_dc_motor_priv_t motor_priv[2];

static rc_actuator_t actuators[2] = {
    { &rc_dc_motor_ops, &motor_cfg[0], &motor_priv[0] },
    { &rc_dc_motor_ops, &motor_cfg[1], &motor_priv[1] },
};

static const rc_joint_desc_t joints[2] = {
    /* The left wheel turns opposite to its motor when mounted mirrored => direction -1 */
    { .name = "wheel_left", .actuator = 0, .mode = RC_MODE_VELOCITY, .direction = -1,
      .offset = 0.0f, .min_pos = -1e9f, .max_pos = 1e9f, .max_vel = 28.0f, .home = 0.0f },
    { .name = "wheel_right", .actuator = 1, .mode = RC_MODE_VELOCITY, .direction = 1,
      .offset = 0.0f, .min_pos = -1e9f, .max_pos = 1e9f, .max_vel = 28.0f, .home = 0.0f },
};

static const rc_diff_drive_cfg_t dd_cfg = {
    .left = { 0 }, .n_left = 1,
    .right = { 1 }, .n_right = 1,
    .wheel_radius = 0.033f,
    .track_width = 0.16f,
    .max_lin_vel = 0.8f,
    .max_ang_vel = 4.0f,
};

static const rc_sensor_adc_cfg_t battery_cfg = { .ch = 0, .scale = 3.3f * 4.0f, .offset = 0.0f };
static const uint8_t bumper_pins[2] = { 4, 5 };
static const rc_sensor_gpio_cfg_t bumper_cfg = { .pins = bumper_pins, .count = 2, .active_low = true };

static rc_sensor_t sensors[2] = {
    { .name = "battery_v", .ops = &rc_sensor_adc_ops, .cfg = &battery_cfg, .priv = NULL },
    { .name = "bumper", .ops = &rc_sensor_gpio_ops, .cfg = &bumper_cfg, .priv = NULL },
};

const rc_robot_desc_t diffdrive_desc = {
    .name = "diffbot",
    .control_hz = 200,
    .telemetry_hz = 20,
    .cmd_timeout_ms = 300,
    .timeout_policy = RC_TIMEOUT_HOLD, /* command loss => velocity to 0 */
    .actuators = actuators,
    .num_actuators = 2,
    .joints = joints,
    .num_joints = 2,
    .sensors = sensors,
    .num_sensors = 2,
    .profile = &rc_profile_diff_drive,
    .profile_cfg = &dd_cfg,
    .profile_priv = NULL,
    .estop_pin = DIFFDRIVE_ESTOP_PIN,
    .estop_active_low = true,
};
