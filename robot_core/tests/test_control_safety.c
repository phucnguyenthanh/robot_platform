/**
 * @file test_control_safety.c
 * @brief TC-STM-*: state machine. TC-CTL-*: control loop.
 *        TC-SAF-*: safety. TC-TLM-*: telemetry.
 */
#include <string.h>

#include "host_sim.h"
#include "tc.h"

/* ------------------------------------------------------------------ */
/* State machine                                                       */
/* ------------------------------------------------------------------ */
static void tc_stm_001(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(robot.state == RC_STATE_ENABLED);
    ticks(1);
    for (int j = 0; j < 18; j++) {
        const rc_joint_desc_t *jd = &hexapod_desc.joints[j];
        float act = (float)jd->direction * jd->home + jd->offset;
        CHECK(sim_pwm_us[j] == servo_us_for(act));
    }
    CHECK(cmd_enable(true) == RC_OK); /* second enable: no error */
}

static void tc_stm_002(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    ticks(2);
    CHECK(sim_pwm_us[0] != 0);
    CHECK(cmd_enable(false) == RC_OK);
    CHECK(robot.state == RC_STATE_DISABLED);
    ticks(2);
    bool off = true;
    for (int ch = 0; ch < 18; ch++) {
        off = off && sim_pwm_us[ch] == 0;
    }
    CHECK(off);

    dd_setup();
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_twist(0.4f, 0.0f) == RC_OK);
    ticks(40);
    CHECK(sim_pwm_duty[0] > 0.1f);
    CHECK(rc_core_enable(&robot, false) == RC_OK);
    CHECK(sim_pwm_duty[0] == 0.0f && sim_pwm_duty[1] == 0.0f);
    ticks(5);
    CHECK(sim_pwm_duty[0] == 0.0f && sim_pwm_duty[1] == 0.0f);
}

static void tc_stm_003(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_joint(0, RC_MODE_POSITION, 0.5f) == RC_ERR_STATE);
    CHECK(cmd_foot(0, 0.10f, 0.0f, -0.08f) == RC_ERR_STATE);
    dd_setup();
    CHECK(cmd_twist(0.2f, 0.0f) == RC_ERR_STATE);
    CHECK(robot.joint[0].target == 0.0f);
}

static void tc_stm_004(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_simple(RC_MSG_ESTOP) == RC_OK);
    CHECK(robot.state == RC_STATE_FAULT);
    CHECK(cmd_enable(true) == RC_ERR_STATE);
    CHECK(cmd_joint(0, RC_MODE_POSITION, 0.1f) == RC_ERR_STATE);
    CHECK(cmd_enable(false) == RC_OK); /* disabling while in FAULT is valid, stays FAULT */
    CHECK(robot.state == RC_STATE_FAULT);
    CHECK(cmd_simple(RC_MSG_CLEAR_FAULT) == RC_OK);
    CHECK(robot.state == RC_STATE_DISABLED && robot.faults == 0);
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(robot.state == RC_STATE_ENABLED);
}

static void tc_stm_005(void)
{
    setup();
    rc_robot_desc_t *d = mini_dc();
    CHECK(rc_core_init(&robot, d) == RC_OK);
    ticks(1);             /* the first encoder sample becomes the zero reference (relative encoder) */
    sim_encoder[0] = 150; /* while disabled, the shaft is turned by hand to 1.5 rad (100 counts/rad) */
    ticks(3);             /* the encoder is still read while disabled */
    CHECK_NEAR(robot.joint[0].state.position, 1.5f, 1e-4);
    CHECK(rc_core_enable(&robot, true) == RC_OK);
    CHECK_NEAR(robot.joint[0].setpoint, 1.5f, 1e-4); /* no jump back to home = 0 */
    CHECK_NEAR(robot.joint[0].target, 1.5f, 1e-4);
    /* Must not rush back to home (0). Note: the hand turn in this test is a 150-count step in 10 ms,
       the filtered velocity is still ~19 rad/s at ENABLE so there is a small transient (~0.07 rad) before it converges. */
    float min_pos = 10.0f;
    for (int i = 0; i < 200; i++) {
        ticks(1);
        min_pos = fminf(min_pos, robot.joint[0].state.position);
    }
    CHECK(min_pos > 1.3f);
    CHECK_NEAR(robot.joint[0].state.position, 1.5f, 0.02);
}

/* ------------------------------------------------------------------ */
/* Control loop                                                        */
/* ------------------------------------------------------------------ */
static void tc_ctl_001(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_joint(0, RC_MODE_POSITION, 0.5f) == RC_OK);
    ticks(1); /* max_vel 3 rad/s @ 50 Hz => 0.06 rad per cycle */
    CHECK_NEAR(robot.joint[0].setpoint, 0.06f, 1e-5);
    ticks(4);
    CHECK_NEAR(robot.joint[0].setpoint, 0.30f, 1e-5);
    ticks(10);
    CHECK_NEAR(robot.joint[0].setpoint, 0.5f, 1e-6); /* stops exactly at the target, no overshoot */
    CHECK(cmd_joint(0, RC_MODE_POSITION, -0.5f) == RC_OK);
    ticks(1);
    CHECK_NEAR(robot.joint[0].setpoint, 0.44f, 1e-5);
}

static void tc_ctl_002(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_joint(0, RC_MODE_POSITION, 5.0f) == RC_OK);
    CHECK_NEAR(robot.joint[0].target, 0.8f, 1e-6);
    ticks(50);
    CHECK_NEAR(robot.joint[0].setpoint, 0.8f, 1e-6);
    CHECK(cmd_joint(2, RC_MODE_POSITION, 0.0f) == RC_OK); /* tibia max = -0.3 */
    CHECK_NEAR(robot.joint[2].target, -0.3f, 1e-6);
}

static void tc_ctl_003(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    ticks(1);
    CHECK(sim_pwm_us[1] == servo_us_for(0.3f));                /* L1 femur, dir +1 */
    CHECK(sim_pwm_us[2] == servo_us_for(-1.9f + 1.5707963f));  /* L1 tibia, offset +pi/2 */
    CHECK(sim_pwm_us[10] == servo_us_for(-0.3f));              /* R1 femur, dir -1 */
    CHECK(sim_pwm_us[11] == servo_us_for(1.9f - 1.5707963f));  /* R1 tibia, dir -1, offset -pi/2 */
    /* Reverse direction: joint state is read back in the joint frame */
    CHECK_NEAR(robot.joint[10].state.position, 0.3f, 1e-6);
    CHECK_NEAR(robot.joint[11].state.position, -1.9f, 1e-6);
}

static void tc_ctl_004(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_joint(40, RC_MODE_POSITION, 0.0f) == RC_ERR_PARAM);
    CHECK(cmd_joint(0, (rc_cmd_mode_t)7, 0.0f) == RC_ERR_PARAM);
    CHECK(cmd_joint(0, RC_MODE_POSITION, NAN) == RC_ERR_PARAM);
    CHECK(cmd_joint(0, RC_MODE_POSITION, INFINITY) == RC_ERR_PARAM);
    CHECK(cmd_joint(0, RC_MODE_VELOCITY, 1.0f) == RC_ERR_UNSUPPORTED);

    /* Multi-joint command with one bad entry: no joint changes */
    uint8_t b[32];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_JOINT_TARGETS);
    rc_w_u8(&w, 2);
    rc_w_u8(&w, 0);
    rc_w_u8(&w, RC_MODE_POSITION);
    rc_w_f32(&w, 0.3f);
    rc_w_u8(&w, 40);
    rc_w_u8(&w, RC_MODE_POSITION);
    rc_w_f32(&w, 0.3f);
    CHECK(transact(&w) == RC_ERR_PARAM);
    CHECK(robot.joint[0].target == 0.0f);
    /* And with two good entries both are applied */
    begin(&w, b, sizeof b, RC_MSG_JOINT_TARGETS);
    rc_w_u8(&w, 2);
    rc_w_u8(&w, 0);
    rc_w_u8(&w, RC_MODE_POSITION);
    rc_w_f32(&w, 0.3f);
    rc_w_u8(&w, 3);
    rc_w_u8(&w, RC_MODE_POSITION);
    rc_w_f32(&w, -0.2f);
    CHECK(transact(&w) == RC_OK);
    CHECK(robot.joint[0].target == 0.3f && robot.joint[3].target == -0.2f);
}

static void tc_ctl_005(void)
{
    setup();
    CHECK(rc_core_init(&robot, mini_dc()) == RC_OK);
    CHECK(rc_core_enable(&robot, true) == RC_OK);
    CHECK(cmd_joint(0, RC_MODE_VELOCITY, 2.0f) == RC_OK);
    CHECK(robot.joint[0].mode == RC_MODE_VELOCITY);
    CHECK(robot.joint[0].setpoint == 0.0f); /* velocity starts from 0 */
    ticks(100);
    CHECK_NEAR(robot.joint[0].state.velocity, 2.0f, 0.1);
    float pos = robot.joint[0].state.position;
    CHECK(pos > 1.5f);
    CHECK(cmd_joint(0, RC_MODE_POSITION, pos) == RC_OK);
    CHECK_NEAR(robot.joint[0].setpoint, pos, 1e-6); /* position starts from the current position */
    ticks(100);
    CHECK_NEAR(robot.joint[0].state.velocity, 0.0f, 0.1);
}

static void tc_ctl_006(void)
{
    setup();
    CHECK(rc_core_init(&robot, mini_dc()) == RC_OK);
    CHECK(rc_core_enable(&robot, true) == RC_OK);
    CHECK(cmd_joint(0, RC_MODE_VELOCITY, 50.0f) == RC_OK);
    CHECK_NEAR(robot.joint[0].target, 8.0f, 1e-6); /* joint max_vel = 8 */
    CHECK(cmd_joint(0, RC_MODE_VELOCITY, -50.0f) == RC_OK);
    CHECK_NEAR(robot.joint[0].target, -8.0f, 1e-6);
    CHECK(cmd_joint(0, RC_MODE_EFFORT, 3.0f) == RC_OK);
    CHECK_NEAR(robot.joint[0].target, 1.0f, 1e-6);
}

static void tc_ctl_007(void)
{
    setup();
    CHECK(rc_core_init(&robot, mini_servo()) == RC_OK);
    CHECK(rc_core_enable(&robot, true) == RC_OK);
    g_updates = 0;
    for (int i = 0; i < 1000; i++) { /* 1 kHz main loop for 1 s */
        rc_posix_advance_us(1000);
        rc_core_spin_once(&robot);
    }
    CHECK(g_updates >= 99 && g_updates <= 101);
    /* Stall for 1 s then resume: no catch-up burst */
    g_updates = 0;
    rc_posix_advance_us(1000000);
    for (int i = 0; i < 100; i++) {
        rc_posix_advance_us(1000);
        rc_core_spin_once(&robot);
    }
    CHECK(g_updates <= 12);
}

static void tc_ctl_008(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_joint(0, RC_MODE_POSITION, 0.6f) == RC_OK);
    ticks(3);
    CHECK_NEAR(robot.joint[0].state.position, robot.joint[0].setpoint, 1e-6);
    CHECK_NEAR(robot.joint[0].state.velocity, 3.0f, 1e-3);
    ticks(20);
    CHECK_NEAR(robot.joint[0].state.velocity, 0.0f, 1e-6);
}

/* ------------------------------------------------------------------ */
/* Safety                                                              */
/* ------------------------------------------------------------------ */
static void tc_saf_001(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_joint(0, RC_MODE_POSITION, -0.8f) == RC_OK);
    ticks(20);
    CHECK(cmd_joint(0, RC_MODE_POSITION, 0.8f) == RC_OK); /* travel 1.6 rad ~ 540 ms */
    ticks(24);                                             /* 480 ms: no timeout yet */
    CHECK((robot.faults & RC_FAULT_CMD_TIMEOUT) == 0);
    ticks(3);                                              /* qua 500 ms */
    CHECK(robot.state == RC_STATE_ENABLED);
    CHECK((robot.faults & RC_FAULT_CMD_TIMEOUT) != 0);
    float held = robot.joint[0].setpoint;
    CHECK(held < 0.79f);
    ticks(10);
    CHECK_NEAR(robot.joint[0].setpoint, held, 1e-6);
    CHECK(sim_pwm_us[0] != 0); /* still holding torque, not limp */
    CHECK(cmd_joint(0, RC_MODE_POSITION, 0.8f) == RC_OK);
    CHECK((robot.faults & RC_FAULT_CMD_TIMEOUT) == 0);
    ticks(20);
    CHECK_NEAR(robot.joint[0].setpoint, 0.8f, 1e-6);
}

static void tc_saf_002(void)
{
    dd_setup();
    CHECK(cmd_enable(true) == RC_OK);
    for (int i = 0; i < 10; i++) {
        CHECK(cmd_twist(0.4f, 0.0f) == RC_OK);
        ticks(20);
    }
    CHECK(robot.joint[0].state.velocity > 10.0f);
    ticks(80); /* 400 ms > 300 ms */
    CHECK((robot.faults & RC_FAULT_CMD_TIMEOUT) != 0);
    CHECK(robot.state == RC_STATE_ENABLED);
    CHECK(robot.joint[0].target == 0.0f && robot.joint[1].target == 0.0f);
    ticks(200);
    CHECK_NEAR(robot.joint[0].state.velocity, 0.0f, 0.5);
    CHECK_NEAR(robot.joint[1].state.velocity, 0.0f, 0.5);
}

static void tc_saf_003(void)
{
    setup();
    sim_gpio[DIFFDRIVE_ESTOP_PIN] = true;
    rc_robot_desc_t d = diffdrive_desc;
    d.timeout_policy = RC_TIMEOUT_DISABLE;
    CHECK(rc_core_init(&robot, &d) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_twist(0.3f, 0.0f) == RC_OK);
    ticks(80);
    CHECK(robot.state == RC_STATE_FAULT);
    CHECK((robot.faults & RC_FAULT_CMD_TIMEOUT) != 0);
    CHECK(sim_pwm_duty[0] == 0.0f && sim_pwm_duty[1] == 0.0f);
    CHECK(cmd_twist(0.3f, 0.0f) == RC_ERR_STATE); /* a new command does NOT recover automatically */
    CHECK(cmd_enable(true) == RC_ERR_STATE);
    CHECK(cmd_simple(RC_MSG_CLEAR_FAULT) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
}

static void tc_saf_004(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    ticks(2);
    uint8_t b[8];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_ESTOP);
    host_send(&w);
    rc_core_poll_comm(&robot);
    host_collect();
    CHECK(robot.state == RC_STATE_FAULT && (robot.faults & RC_FAULT_ESTOP_SW));
    bool off = true;
    for (int ch = 0; ch < 18; ch++) {
        off = off && sim_pwm_us[ch] == 0;
    }
    CHECK(off);
    const msg_t *st = find_msg(RC_MSG_STATUS); /* STATUS sent immediately, without waiting for the telemetry period */
    CHECK(st && st->d[2] == RC_STATE_FAULT && (st->d[3] & RC_FAULT_ESTOP_SW));
    CHECK(find_msg(RC_MSG_ACK) != NULL);
    ticks(5);
    off = true;
    for (int ch = 0; ch < 18; ch++) {
        off = off && sim_pwm_us[ch] == 0;
    }
    CHECK(off);
}

static void tc_saf_005(void)
{
    dd_setup();
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(cmd_twist(0.3f, 0.0f) == RC_OK);
    ticks(10);
    sim_gpio[DIFFDRIVE_ESTOP_PIN] = false; /* press the button (active low) */
    ticks(1);                              /* react within 1 cycle */
    CHECK(robot.state == RC_STATE_FAULT && (robot.faults & RC_FAULT_ESTOP_HW));
    CHECK(sim_pwm_duty[0] == 0.0f && sim_pwm_duty[1] == 0.0f);
    CHECK(cmd_simple(RC_MSG_CLEAR_FAULT) == RC_ERR_STATE); /* still pressed */
    sim_gpio[DIFFDRIVE_ESTOP_PIN] = true;
    ticks(1);
    CHECK(robot.state == RC_STATE_FAULT); /* releasing the button does NOT recover automatically */
    CHECK(cmd_simple(RC_MSG_CLEAR_FAULT) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
}

static void tc_saf_006(void)
{
    dd_setup();
    sim_gpio[DIFFDRIVE_ESTOP_PIN] = false;
    CHECK(cmd_enable(true) == RC_ERR_STATE);
    CHECK(robot.state == RC_STATE_FAULT && (robot.faults & RC_FAULT_ESTOP_HW));
    CHECK(sim_pwm_duty[0] == 0.0f);
}

static bool g_fail_write;
static rc_err_t failing_write(rc_actuator_t *a, rc_cmd_mode_t m, float v)
{
    if (g_fail_write) {
        return RC_ERR_HW;
    }
    return rc_servo_pwm_ops.write(a, m, v);
}

static void tc_saf_007(void)
{
    setup();
    static rc_actuator_ops_t failing_ops;
    failing_ops = rc_servo_pwm_ops;
    failing_ops.write = failing_write;
    rc_robot_desc_t *d = mini_servo();
    d->actuators[1].ops = &failing_ops;
    g_fail_write = false;
    CHECK(rc_core_init(&robot, d) == RC_OK);
    CHECK(rc_core_enable(&robot, true) == RC_OK);
    ticks(2);
    CHECK(sim_pwm_us[0] != 0 && sim_pwm_us[1] != 0);
    g_fail_write = true;
    ticks(1);
    CHECK(robot.state == RC_STATE_FAULT && (robot.faults & RC_FAULT_DRIVER));
    CHECK(sim_pwm_us[0] == 0 && sim_pwm_us[1] == 0); /* all actuators are disabled */
    g_fail_write = false;
}

/* ------------------------------------------------------------------ */
/* Telemetry                                                           */
/* ------------------------------------------------------------------ */
static void tc_tlm_001(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    host_collect();
    ticks(50); /* 1 s, telemetry 10 Hz */
    host_collect();
    int n = count_msg(RC_MSG_JOINT_STATE);
    CHECK(n >= 9 && n <= 11);
    const msg_t *js = find_msg(RC_MSG_JOINT_STATE);
    CHECK(js && js->d[6] == 18 && js->len == 7 + 18 * 8);
    CHECK(count_msg(RC_MSG_STATUS) == n);
    CHECK(count_msg(RC_MSG_SENSOR_DATA) == 2 * n);
    const msg_t *st = find_msg(RC_MSG_STATUS);
    CHECK(st && st->len == 13 && st->d[2] == RC_STATE_DISABLED);
}

static void tc_tlm_002(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    uint8_t b[8];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_SET_TELEMETRY);
    rc_w_u16(&w, 0);
    CHECK(transact(&w) == RC_OK);
    ticks(50);
    host_collect();
    CHECK(count_msg(RC_MSG_JOINT_STATE) == 0);
    begin(&w, b, sizeof b, RC_MSG_SET_TELEMETRY);
    rc_w_u16(&w, 25);
    CHECK(transact(&w) == RC_OK);
    ticks(50);
    host_collect();
    int n = count_msg(RC_MSG_JOINT_STATE);
    CHECK(n >= 24 && n <= 26);
    begin(&w, b, sizeof b, RC_MSG_SET_TELEMETRY);
    rc_w_u16(&w, 51); /* > control_hz */
    CHECK(transact(&w) == RC_ERR_RANGE);
}

static void tc_tlm_003(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    sim_adc[0] = 0.5f;    /* 0.5 * 3.3 * 4 = 6.6 V */
    sim_gpio[0] = false;  /* pin 0 touches the ground (active low) */
    for (int i = 1; i <= 5; i++) {
        sim_gpio[i] = true;
    }
    ticks(5);
    host_collect();
    bool seen0 = false, seen1 = false;
    for (int i = 0; i < msg_count(); i++) {
        const msg_t *m = msg_at(i);
        if (m->d[0] != RC_MSG_SENSOR_DATA) {
            continue;
        }
        rc_reader_t r;
        rc_reader_init(&r, m->d, (size_t)m->len);
        r.pos = 6;
        CHECK(rc_r_u8(&r) == 1);
        uint8_t idx = rc_r_u8(&r);
        uint8_t k = rc_r_u8(&r);
        if (idx == 0) {
            seen0 = true;
            CHECK(k == 1);
            CHECK_NEAR(rc_r_f32(&r), 6.6f, 1e-4);
        } else if (idx == 1) {
            seen1 = true;
            CHECK(k == 6);
            CHECK(rc_r_f32(&r) == 1.0f);
            for (int j = 1; j < 6; j++) {
                CHECK(rc_r_f32(&r) == 0.0f);
            }
        }
    }
    CHECK(seen0 && seen1);
}

static void tc_tlm_004(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK); /* 50 Hz */
    uint8_t b[8];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_SET_TELEMETRY);
    rc_w_u16(&w, 25);
    CHECK(transact(&w) == RC_OK);
    host_collect();
    /* 10 s with a jittery period: 20 ms ± 0..1.5 ms (like a real RTOS/Linux thread) */
    static const int jitter_us[] = {0, -1500, 900, -300, 1500, -1200, 400, -800, 1100, -50};
    int n = 0;
    for (int i = 0; i < 500; i++) {
        uint32_t us = (uint32_t)(20000 + jitter_us[i % 10]);
        rc_posix_advance_us(us);
        rc_core_control_tick(&robot, (float)us * 1e-6f);
        if (i % 50 == 49) {
            host_collect();
            n += count_msg(RC_MSG_JOINT_STATE);
        }
    }
    printf("    25 Hz with jitter: %d JOINT_STATE / 10 s\n", n);
    CHECK(n >= 245 && n <= 255);
}

const tc_entry_t tc_control_safety[] = {
    {"TC-STM-001", "ENABLE: DISABLED -> ENABLED, servos go to home", tc_stm_001},
    {"TC-STM-002", "DISABLE cuts power (servo 0 µs, duty 0)", tc_stm_002},
    {"TC-STM-003", "Motion commands rejected while not ENABLED", tc_stm_003},
    {"TC-STM-004", "Cycle FAULT -> CLEAR_FAULT -> DISABLED -> ENABLED", tc_stm_004},
    {"TC-STM-005", "ENABLE with a feedback actuator starts from the measured position", tc_stm_005},
    {"TC-CTL-001", "Position joint rate limit (max_vel * dt)", tc_ctl_001},
    {"TC-CTL-002", "Position target clamped to [min_pos, max_pos]", tc_ctl_002},
    {"TC-CTL-003", "direction/offset transform in both directions", tc_ctl_003},
    {"TC-CTL-004", "Reject bad targets; multi-joint commands are atomic", tc_ctl_004},
    {"TC-CTL-005", "VELOCITY <-> POSITION mode switch without a jump", tc_ctl_005},
    {"TC-CTL-006", "Velocity clamped to ±max_vel and effort to ±1", tc_ctl_006},
    {"TC-CTL-007", "spin_once keeps the rate, no catch-up burst after a delay", tc_ctl_007},
    {"TC-CTL-008", "State estimation for open-loop actuators", tc_ctl_008},
    {"TC-SAF-001", "Command loss (HOLD): hold position mid-move, auto-recover", tc_saf_001},
    {"TC-SAF-002", "Command loss (HOLD): velocity joints go to 0", tc_saf_002},
    {"TC-SAF-003", "Command loss (DISABLE): enter FAULT, requires CLEAR_FAULT", tc_saf_003},
    {"TC-SAF-004", "Software E-stop: cut power, send STATUS immediately", tc_saf_004},
    {"TC-SAF-005", "Hardware E-stop: react within 1 cycle, block CLEAR while pressed", tc_saf_005},
    {"TC-SAF-006", "Cannot ENABLE while the E-stop button is pressed", tc_saf_006},
    {"TC-SAF-007", "Driver write error -> FAULT DRIVER, all actuators disabled", tc_saf_007},
    {"TC-TLM-001", "Telemetry at the right rate and format", tc_tlm_001},
    {"TC-TLM-002", "SET_TELEMETRY: off, change rate, reject > control_hz", tc_tlm_002},
    {"TC-TLM-003", "ADC sensor values (scale) and GPIO (active low)", tc_tlm_003},
    {"TC-TLM-004", "Telemetry keeps its rate when the control period has jitter", tc_tlm_004},
};
const size_t tc_control_safety_n = RC_ARRAY_LEN(tc_control_safety);
