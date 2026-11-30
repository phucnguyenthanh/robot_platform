/**
 * @file test_drivers.c
 * @brief TC-DRV-*: servo, DC motor and sensor drivers.
 */
#include <limits.h>

#include "host_sim.h"
#include "tc.h"

static void tc_drv_001(void)
{
    setup();
    static const rc_servo_pwm_cfg_t c = {3, 1000, 2000, -1.0f, 1.0f};
    static rc_servo_pwm_priv_t p;
    rc_actuator_t a = {&rc_servo_pwm_ops, &c, &p};
    CHECK(a.ops->init(&a) == RC_OK);
    CHECK(sim_pwm_us[3] == 0);
    CHECK(a.ops->enable(&a, true) == RC_OK);
    const float in[] = {-1.0f, 0.0f, 0.5f, 1.0f, 5.0f, -5.0f};
    const uint32_t out[] = {1000, 1500, 1750, 2000, 2000, 1000};
    for (size_t i = 0; i < RC_ARRAY_LEN(in); i++) {
        CHECK(a.ops->write(&a, RC_MODE_POSITION, in[i]) == RC_OK);
        CHECK(sim_pwm_us[3] == out[i]);
    }
    static const rc_servo_pwm_cfg_t bad = {3, 2000, 1000, -1.0f, 1.0f};
    rc_actuator_t b = {&rc_servo_pwm_ops, &bad, &p};
    CHECK(b.ops->init(&b) == RC_ERR_PARAM);
}

static void tc_drv_002(void)
{
    setup();
    static const rc_servo_pwm_cfg_t c = {4, 500, 2500, -1.5f, 1.5f};
    static rc_servo_pwm_priv_t p;
    rc_actuator_t a = {&rc_servo_pwm_ops, &c, &p};
    CHECK(rc_servo_pwm_ops.modes == RC_MODE_BIT(RC_MODE_POSITION));
    CHECK(rc_servo_pwm_ops.read == NULL);
    CHECK(a.ops->init(&a) == RC_OK);
    CHECK(a.ops->write(&a, RC_MODE_VELOCITY, 1.0f) == RC_ERR_UNSUPPORTED);
    CHECK(a.ops->write(&a, RC_MODE_POSITION, 0.5f) == RC_OK);
    CHECK(sim_pwm_us[4] == 0); /* not enabled: no pulses */
    CHECK(a.ops->enable(&a, true) == RC_OK);
    CHECK(sim_pwm_us[4] == 0); /* enable does not emit pulses by itself */
    CHECK(a.ops->write(&a, RC_MODE_POSITION, 0.0f) == RC_OK);
    CHECK(sim_pwm_us[4] == 1500);
    CHECK(a.ops->enable(&a, false) == RC_OK);
    CHECK(sim_pwm_us[4] == 0);
}

static void tc_drv_003(void)
{
    dd_setup();
    CHECK(cmd_enable(true) == RC_OK);
    for (int i = 0; i < 20; i++) { /* 2 s */
        CHECK(cmd_twist(0.5f, 0.0f) == RC_OK);
        ticks(20);
    }
    float target = 0.5f / 0.033f;
    CHECK_NEAR(robot.joint[0].state.velocity, target, target * 0.05f);
    CHECK_NEAR(robot.joint[1].state.velocity, target, target * 0.05f);
    CHECK(robot.joint[0].state.position > 10.0f); /* wheel has turned > 10 rad */
}

static void tc_drv_004(void)
{
    setup();
    static const rc_dc_motor_cfg_t c = {
        .pwm_ch = 2, .dir_pin = 2, .dir_pin2 = RC_NO_PIN, .enc_ch = 2, .invert_encoder = false,
        .counts_per_unit = 100.0f, .max_vel = 10.0f, .vel_filter = 1.0f,
    };
    static rc_dc_motor_priv_t p;
    rc_actuator_t a = {&rc_dc_motor_ops, &c, &p};
    rc_joint_state_t s;
    CHECK(a.ops->init(&a) == RC_OK);
    sim_encoder[2] = INT32_MAX - 50;
    a.ops->update(&a, 0.01f); /* first sample: taken as the reference */
    CHECK(a.ops->read(&a, &s) == RC_OK && s.position == 0.0f);
    sim_encoder[2] = (int32_t)((uint32_t)INT32_MAX - 50u + 100u); /* wraps past INT32_MAX */
    a.ops->update(&a, 0.01f);
    a.ops->read(&a, &s);
    CHECK_NEAR(s.position, 1.0f, 1e-5);
    CHECK_NEAR(s.velocity, 100.0f, 1e-3);
    sim_encoder[2] = (int32_t)((uint32_t)sim_encoder[2] - 300u); /* wraps backwards */
    a.ops->update(&a, 0.01f);
    a.ops->read(&a, &s);
    CHECK_NEAR(s.position, -2.0f, 1e-5);

    static const rc_dc_motor_cfg_t ci = {
        .pwm_ch = 3, .dir_pin = 3, .dir_pin2 = RC_NO_PIN, .enc_ch = 3, .invert_encoder = true,
        .counts_per_unit = 100.0f, .max_vel = 10.0f, .vel_filter = 1.0f,
    };
    static rc_dc_motor_priv_t pi;
    rc_actuator_t b = {&rc_dc_motor_ops, &ci, &pi};
    CHECK(b.ops->init(&b) == RC_OK);
    b.ops->update(&b, 0.01f);
    sim_encoder[3] = 50;
    b.ops->update(&b, 0.01f);
    b.ops->read(&b, &s);
    CHECK_NEAR(s.position, -0.5f, 1e-5); /* reversed encoder */
}

static void tc_drv_005(void)
{
    setup();
    static const rc_dc_motor_cfg_t c = {
        .pwm_ch = 4, .dir_pin = 4, .dir_pin2 = RC_NO_PIN, .enc_ch = RC_NO_PIN,
        .counts_per_unit = 0.0f, .max_vel = 30.0f,
    };
    static rc_dc_motor_priv_t p;
    rc_actuator_t a = {&rc_dc_motor_openloop_ops, &c, &p};
    rc_actuator_t needs_enc = {&rc_dc_motor_ops, &c, &p};
    CHECK(needs_enc.ops->init(&needs_enc) == RC_ERR_PARAM); /* the encoder ops require an encoder */
    CHECK(a.ops->init(&a) == RC_OK);
    CHECK(!(rc_dc_motor_openloop_ops.modes & RC_MODE_BIT(RC_MODE_POSITION)));
    CHECK(rc_dc_motor_openloop_ops.read == NULL);
    CHECK(a.ops->enable(&a, true) == RC_OK);
    a.ops->write(&a, RC_MODE_VELOCITY, 15.0f);
    a.ops->update(&a, 0.01f);
    CHECK_NEAR(sim_pwm_duty[4], 0.5f, 1e-6);
    CHECK(sim_gpio[4] == true);
    a.ops->write(&a, RC_MODE_EFFORT, -0.25f);
    a.ops->update(&a, 0.01f);
    CHECK_NEAR(sim_pwm_duty[4], 0.25f, 1e-6);
    CHECK(sim_gpio[4] == false);
}

static void tc_drv_006(void)
{
    setup();
    static const rc_dc_motor_cfg_t c = {
        .pwm_ch = 6, .dir_pin = 6, .dir_pin2 = 7, .enc_ch = RC_NO_PIN, .max_vel = 30.0f,
    };
    static rc_dc_motor_priv_t p;
    rc_actuator_t a = {&rc_dc_motor_openloop_ops, &c, &p};
    CHECK(a.ops->init(&a) == RC_OK);
    CHECK(sim_pwm_duty[6] == 0.0f);
    a.ops->write(&a, RC_MODE_VELOCITY, 15.0f);
    a.ops->update(&a, 0.01f);
    CHECK(sim_pwm_duty[6] == 0.0f); /* not enabled: not running */
    CHECK(a.ops->enable(&a, true) == RC_OK);
    a.ops->update(&a, 0.01f);
    CHECK(sim_gpio[6] == true && sim_gpio[7] == false);
    a.ops->write(&a, RC_MODE_VELOCITY, -15.0f);
    a.ops->update(&a, 0.01f);
    CHECK(sim_gpio[6] == false && sim_gpio[7] == true);
    CHECK_NEAR(sim_pwm_duty[6], 0.5f, 1e-6);
    a.ops->write(&a, RC_MODE_EFFORT, 2.0f);
    a.ops->update(&a, 0.01f);
    CHECK_NEAR(sim_pwm_duty[6], 1.0f, 1e-6); /* duty is clamped */
    CHECK(a.ops->enable(&a, false) == RC_OK);
    CHECK(sim_pwm_duty[6] == 0.0f);
}

static void tc_drv_007(void)
{
    setup();
    static const rc_sensor_adc_cfg_t ac = {2, 10.0f, -1.0f};
    rc_sensor_t s = {"adc", &rc_sensor_adc_ops, &ac, NULL};
    float v[8];
    CHECK(s.ops->init(&s) == RC_OK);
    sim_adc[2] = 0.25f;
    CHECK(s.ops->read(&s, v, 8) == 1);
    CHECK_NEAR(v[0], 1.5f, 1e-6);
    CHECK(s.ops->read(&s, v, 0) == 0);

    static const uint8_t pins[3] = {8, 9, 10};
    static const rc_sensor_gpio_cfg_t gh = {pins, 3, false};
    rc_sensor_t g = {"gpio", &rc_sensor_gpio_ops, &gh, NULL};
    CHECK(g.ops->init(&g) == RC_OK);
    sim_gpio[8] = true;
    sim_gpio[9] = false;
    sim_gpio[10] = true;
    CHECK(g.ops->read(&g, v, 8) == 3);
    CHECK(v[0] == 1.0f && v[1] == 0.0f && v[2] == 1.0f);
    CHECK(g.ops->read(&g, v, 2) == 2); /* honours max */

    rc_hal_t no_adc = rc_sim_hal;
    no_adc.adc_read = NULL;
    rc_hal_register(&no_adc);
    CHECK(s.ops->init(&s) == RC_ERR_HW);
    rc_hal_register(&rc_sim_hal);
}

const tc_entry_t tc_drivers[] = {
    {"TC-DRV-001", "Servo: linear angle -> pulse width mapping, clamped at limits", tc_drv_001},
    {"TC-DRV-002", "Servo: POSITION mode only, no pulses when disabled", tc_drv_002},
    {"TC-DRV-003", "DC + encoder: PI velocity tracking error <= 5% after 2 s", tc_drv_003},
    {"TC-DRV-004", "DC: 32-bit encoder wrap-around and reversed encoder", tc_drv_004},
    {"TC-DRV-005", "Open-loop DC: duty = v/max_vel, no encoder needed", tc_drv_005},
    {"TC-DRV-006", "DC: IN1/IN2 direction pins, duty clamping, off goes to 0", tc_drv_006},
    {"TC-DRV-007", "ADC (scale/offset) and GPIO sensors; missing HAL -> HW", tc_drv_007},
};
const size_t tc_drivers_n = RC_ARRAY_LEN(tc_drivers);
