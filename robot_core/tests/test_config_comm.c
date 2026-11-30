/**
 * @file test_config_comm.c
 * @brief TC-CFG-*: configuration checks. TC-COM-*: command handling and communication.
 */
#include <math.h>
#include <string.h>

#include "host_sim.h"
#include "tc.h"

/* ------------------------------------------------------------------ */
/* Configuration                                                       */
/* ------------------------------------------------------------------ */
static void tc_cfg_001(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(robot.state == RC_STATE_DISABLED && robot.faults == 0);
    ticks(5);
    bool all_off = true;
    for (int ch = 0; ch < 18; ch++) {
        all_off = all_off && sim_pwm_us[ch] == 0;
    }
    CHECK(all_off); /* no pulses before ENABLE */
    for (int j = 0; j < 18; j++) {
        CHECK(robot.joint[j].target == hexapod_desc.joints[j].home);
    }

    dd_setup();
    ticks(5);
    CHECK(robot.state == RC_STATE_DISABLED);
    CHECK(sim_pwm_duty[0] == 0.0f && sim_pwm_duty[1] == 0.0f);
}

static void tc_cfg_002(void)
{
    setup();
    rc_robot_desc_t *d = mini_servo();
    CHECK(rc_core_init(&robot, d) == RC_OK);

    rc_joint_desc_t *j = (rc_joint_desc_t *)d->joints;
    j[1].actuator = 0; /* two joints share one actuator */
    CHECK(rc_core_init(&robot, d) == RC_ERR_PARAM);
    d = mini_servo();
    j = (rc_joint_desc_t *)d->joints;
    j[1].actuator = 5; /* non-existent actuator */
    CHECK(rc_core_init(&robot, d) == RC_ERR_PARAM);
    d = mini_servo();
    j = (rc_joint_desc_t *)d->joints;
    j[1].mode = RC_MODE_VELOCITY; /* driver does not support it */
    CHECK(rc_core_init(&robot, d) == RC_ERR_UNSUPPORTED);
    d = mini_servo();
    j = (rc_joint_desc_t *)d->joints;
    j[1].home = 3.0f; /* home outside the limits */
    CHECK(rc_core_init(&robot, d) == RC_ERR_PARAM);
    d = mini_servo();
    j = (rc_joint_desc_t *)d->joints;
    j[0].max_vel = 0.0f;
    CHECK(rc_core_init(&robot, d) == RC_ERR_PARAM);
    d = mini_servo();
    j = (rc_joint_desc_t *)d->joints;
    j[0].min_pos = 2.0f; /* min > max */
    CHECK(rc_core_init(&robot, d) == RC_ERR_PARAM);
    d = mini_servo();
    d->control_hz = 0;
    CHECK(rc_core_init(&robot, d) == RC_ERR_PARAM);
    d = mini_servo();
    d->telemetry_hz = 101; /* > control_hz */
    CHECK(rc_core_init(&robot, d) == RC_ERR_PARAM);
    d = mini_servo();
    d->num_joints = RC_MAX_JOINTS + 1;
    CHECK(rc_core_init(&robot, d) == RC_ERR_PARAM);
    d = mini_servo();
    d->actuators[1].ops = NULL;
    CHECK(rc_core_init(&robot, d) == RC_ERR_PARAM);
    CHECK(rc_core_init(&robot, NULL) == RC_ERR_PARAM);
    CHECK(rc_core_init(NULL, mini_servo()) == RC_ERR_PARAM);
}

static void tc_cfg_003(void)
{
    setup();
    rc_hal_register(NULL);
    CHECK(rc_core_init(&robot, mini_servo()) == RC_ERR_HW);
    rc_hal_t no_pwm = rc_sim_hal;
    no_pwm.pwm_set_pulse_us = NULL; /* board has no servo PWM */
    rc_hal_register(&no_pwm);
    CHECK(rc_core_init(&robot, mini_servo()) == RC_ERR_HW);
    rc_hal_register(&rc_sim_hal);
    CHECK(rc_core_init(&robot, mini_servo()) == RC_OK);
}

static void tc_cfg_004(void)
{
    setup();
    rc_robot_desc_t d = hexapod_desc;
    static const rc_leg_cfg_t bad_leg = {99, 1, 2, 0.03f, 0.06f, 0.09f};
    static const rc_legged_cfg_t bad_legged = {&bad_leg, 1};
    d.profile_cfg = &bad_legged;
    CHECK(rc_core_init(&robot, &d) == RC_ERR_PARAM);
    d.profile_cfg = NULL;
    CHECK(rc_core_init(&robot, &d) == RC_ERR_PARAM);

    rc_robot_desc_t e = diffdrive_desc;
    rc_joint_desc_t jj[2];
    memcpy(jj, diffdrive_desc.joints, sizeof jj);
    jj[0].mode = RC_MODE_POSITION; /* wheels must be VELOCITY */
    e.joints = jj;
    sim_gpio[DIFFDRIVE_ESTOP_PIN] = true;
    CHECK(rc_core_init(&robot, &e) == RC_ERR_PARAM);
    rc_diff_drive_cfg_t c = *(const rc_diff_drive_cfg_t *)diffdrive_desc.profile_cfg;
    c.wheel_radius = 0.0f;
    e = diffdrive_desc;
    e.profile_cfg = &c;
    CHECK(rc_core_init(&robot, &e) == RC_ERR_PARAM);
}

/** SET_JOINT_CALIB with n entries (joint, direction, offset); returns the ACK error code. */
static int cmd_calib(int n, const uint8_t *joint, const int8_t *dir, const float *off)
{
    uint8_t b[RC_MAX_PAYLOAD];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_SET_JOINT_CALIB);
    rc_w_u8(&w, (uint8_t)n);
    for (int i = 0; i < n; i++) {
        rc_w_u8(&w, joint[i]);
        rc_w_u8(&w, (uint8_t)dir[i]);
        rc_w_f32(&w, off[i]);
    }
    return transact(&w);
}

static void tc_cfg_005(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    /* Starts from the descriptor values */
    CHECK(robot.joint[2].offset == hexapod_desc.joints[2].offset && robot.joint[10].direction == -1.0f);

    /* DISABLED: applied; ENABLE then drives the servo with the new transform */
    const uint8_t j0[] = {0};
    const int8_t dneg[] = {-1};
    const float o02[] = {0.2f};
    CHECK(cmd_calib(1, j0, dneg, o02) == RC_OK);
    CHECK(robot.joint[0].direction == -1.0f && robot.joint[0].offset == 0.2f);
    CHECK(cmd_enable(true) == RC_OK);
    ticks(1);
    CHECK(sim_pwm_us[0] == servo_us_for(-1.0f * hexapod_desc.joints[0].home + 0.2f));

    /* ENABLED: re-sending identical values is accepted, a real change is refused */
    CHECK(cmd_calib(1, j0, dneg, o02) == RC_OK);
    const float o03[] = {0.3f};
    CHECK(cmd_calib(1, j0, dneg, o03) == RC_ERR_STATE);
    CHECK(robot.joint[0].offset == 0.2f);
    CHECK(cmd_enable(false) == RC_OK);

    /* Atomic and validated: nothing changes when any entry is bad */
    const uint8_t jbad[] = {1, 40};
    const int8_t dpos2[] = {1, 1};
    const float o_two[] = {0.1f, 0.1f};
    CHECK(cmd_calib(2, jbad, dpos2, o_two) == RC_ERR_PARAM);
    CHECK(robot.joint[1].offset == hexapod_desc.joints[1].offset);
    const uint8_t j1[] = {1};
    const int8_t d2[] = {2};
    CHECK(cmd_calib(1, j1, d2, o02) == RC_ERR_PARAM);
    const float onan[] = {NAN};
    const int8_t dpos[] = {1};
    CHECK(cmd_calib(1, j1, dpos, onan) == RC_ERR_PARAM);
    CHECK(cmd_calib(0, j1, dpos, o02) == RC_ERR_PARAM);
    uint8_t b[16];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_SET_JOINT_CALIB);
    rc_w_u8(&w, 1);
    rc_w_u8(&w, 1); /* entry 1 byte short */
    rc_w_u8(&w, 1);
    rc_w_u16(&w, 0);
    CHECK(transact(&w) == RC_ERR_PARAM);
    CHECK(robot.joint[1].direction == 1.0f && robot.joint[1].offset == hexapod_desc.joints[1].offset);

    /* GET_JOINT_CALIB: every joint in index order, same seq, no ACK */
    begin(&w, b, sizeof b, RC_MSG_GET_JOINT_CALIB);
    CHECK(transact(&w) == 99);
    const msg_t *m = find_msg(RC_MSG_JOINT_CALIB);
    CHECK(m != NULL);
    if (m) {
        CHECK(m->d[1] == w.buf[1] && m->len == 3 + 18 * 5 && m->d[2] == 18);
        rc_reader_t rd;
        rc_reader_init(&rd, m->d + 3, (size_t)m->len - 3);
        int8_t d0 = (int8_t)rc_r_u8(&rd);
        float f0 = rc_r_f32(&rd);
        CHECK(d0 == -1 && f0 == 0.2f);
        (void)rc_r_u8(&rd);
        (void)rc_r_f32(&rd);
        CHECK((int8_t)rc_r_u8(&rd) == 1); /* joint 2: L1_tibia */
        CHECK_NEAR(rc_r_f32(&rd), 1.5707963f, 1e-6);
    }

    /* Feedback actuator: the measured position is read back through the new transform */
    setup();
    CHECK(rc_core_init(&robot, mini_dc()) == RC_OK);
    ticks(1);
    sim_encoder[0] = 120; /* 1.2 rad at the actuator */
    ticks(2);
    CHECK_NEAR(robot.joint[0].state.position, 1.2f, 1e-5);
    const int8_t dn[] = {-1};
    const float o05[] = {0.5f};
    CHECK(cmd_calib(1, j0, dn, o05) == RC_OK);
    ticks(1);
    CHECK_NEAR(robot.joint[0].state.position, -(1.2f - 0.5f), 1e-5);

    /* A new rc_core_init returns to the descriptor values (calibration lives in RAM only) */
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(robot.joint[0].direction == 1.0f && robot.joint[0].offset == 0.0f);
}

/* ------------------------------------------------------------------ */
/* Communication                                                       */
/* ------------------------------------------------------------------ */
static void tc_com_001(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_ping() == 0);
    const msg_t *pong = find_msg(RC_MSG_PONG);
    CHECK(pong && pong->d[2] == RC_PROTOCOL_VERSION);
    CHECK(find_msg(RC_MSG_ACK) == NULL); /* PING has no ACK */

    /* PING keeps the watchdog alive: 3 s of PINGs only, no timeout */
    CHECK(cmd_enable(true) == RC_OK);
    for (int i = 0; i < 10; i++) {
        ticks(15); /* 300 ms < 500 ms */
        CHECK(cmd_ping() == 0);
    }
    CHECK((robot.faults & RC_FAULT_CMD_TIMEOUT) == 0);
}

static void tc_com_002(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    uint8_t b[8];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_GET_INFO);
    host_send(&w);
    rc_core_poll_comm(&robot);
    host_collect();
    const msg_t *info = find_msg(RC_MSG_INFO);
    CHECK(info != NULL);
    if (!info) {
        return;
    }
    rc_reader_t r;
    rc_reader_init(&r, info->d, (size_t)info->len);
    r.pos = 2;
    CHECK(rc_r_u8(&r) == RC_PROTOCOL_VERSION);
    CHECK(rc_r_u8(&r) == 18);
    CHECK(rc_r_u8(&r) == 2);
    CHECK(rc_r_u16(&r) == 50);
    uint8_t n = rc_r_u8(&r);
    CHECK(n == 7 && memcmp(info->d + r.pos, "hexapod", 7) == 0);
    r.pos += n;
    n = rc_r_u8(&r);
    CHECK(n == 6 && memcmp(info->d + r.pos, "legged", 6) == 0);
    CHECK(count_msg(RC_MSG_JOINT_INFO) == 18);
    for (int i = 0; i < msg_count(); i++) {
        const msg_t *m = msg_at(i);
        if (m->d[0] == RC_MSG_JOINT_INFO && m->d[2] == 2) {
            rc_reader_init(&r, m->d, (size_t)m->len);
            r.pos = 3;
            CHECK(rc_r_u8(&r) == RC_MODE_POSITION);
            CHECK(rc_r_f32(&r) == -2.6f);
            CHECK(rc_r_f32(&r) == -0.3f);
            CHECK(rc_r_f32(&r) == 3.0f);
            n = rc_r_u8(&r);
            CHECK(n == 8 && memcmp(m->d + r.pos, "L1_tibia", 8) == 0);
        }
        if (m->d[0] == RC_MSG_INFO || m->d[0] == RC_MSG_JOINT_INFO) {
            CHECK(m->d[1] == w.buf[1]); /* the reply carries the command's seq */
        }
    }
}

static void tc_com_003(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_simple(0x7F) == RC_ERR_UNSUPPORTED);
    CHECK(cmd_simple(0x80) == RC_ERR_UNSUPPORTED); /* an MCU->host message sent back */
    uint8_t b[16];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_PROFILE_CMD);
    rc_w_u8(&w, 77); /* non-existent profile command */
    CHECK(cmd_enable(true) == RC_OK);
    CHECK(transact(&w) == RC_ERR_UNSUPPORTED);

    setup();
    CHECK(rc_core_init(&robot, mini_servo()) == RC_OK); /* profile without on_command */
    CHECK(cmd_enable(true) == RC_OK);
    begin(&w, b, sizeof b, RC_MSG_PROFILE_CMD);
    rc_w_u8(&w, 1);
    CHECK(transact(&w) == RC_ERR_UNSUPPORTED);

    setup();
    rc_robot_desc_t *d = mini_servo();
    d->profile = &rc_profile_joint_direct; /* per-joint-only profile */
    CHECK(rc_core_init(&robot, d) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    begin(&w, b, sizeof b, RC_MSG_PROFILE_CMD);
    rc_w_u8(&w, 1);
    CHECK(transact(&w) == RC_ERR_UNSUPPORTED);
    CHECK(cmd_joint(0, RC_MODE_POSITION, 0.5f) == RC_OK);
}

static void tc_com_004(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    const uint8_t junk[] = {0x05, 0x11, 0x22, 0x33, 0x00, 0x00};
    uint32_t bad0 = robot.rx_frames_bad, ok0 = robot.rx_frames_ok;
    host_send_raw(junk, sizeof junk);
    rc_core_poll_comm(&robot);
    CHECK(robot.rx_frames_bad == bad0 + 1); /* consecutive "0x00 0x00" does not count as a frame */
    CHECK(robot.rx_frames_ok == ok0);
    /* Garbage WITHOUT 0x00, then 0x00 and a valid frame: the valid frame is still handled */
    const uint8_t noise[] = {0x99, 0x98, 0x97, 0x00};
    host_send_raw(noise, sizeof noise);
    CHECK(cmd_ping() == 0);
    CHECK(robot.rx_frames_bad == bad0 + 2);
    /* A good frame between several bad frames */
    for (int i = 0; i < 5; i++) {
        host_send_raw(junk, 5);
        CHECK(cmd_ping() == 0);
    }
}

static void tc_com_005(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    static uint8_t big[RC_MAX_FRAME + 50];
    memset(big, 0x42, sizeof big);
    uint32_t bad0 = robot.rx_frames_bad;
    host_send_raw(big, sizeof big);
    const uint8_t z = 0;
    host_send_raw(&z, 1);
    for (int i = 0; i < 4; i++) {
        rc_core_poll_comm(&robot);
    }
    CHECK(robot.rx_frames_bad == bad0 + 1);
    CHECK(robot.rx_len == 0 && !robot.rx_overflow);
    CHECK(cmd_ping() == 0);
}

static void tc_com_006(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    CHECK(cmd_enable(true) == RC_OK);
    uint8_t b[32];
    rc_writer_t w;

    begin(&w, b, sizeof b, RC_MSG_JOINT_TARGETS); /* claims 2 joints but has only 1 */
    rc_w_u8(&w, 2);
    rc_w_u8(&w, 0);
    rc_w_u8(&w, 0);
    rc_w_f32(&w, 0.1f);
    CHECK(transact(&w) == RC_ERR_PARAM);

    begin(&w, b, sizeof b, RC_MSG_ENABLE); /* missing body */
    CHECK(transact(&w) == RC_ERR_PARAM);

    begin(&w, b, sizeof b, RC_MSG_PROFILE_CMD); /* missing cmd */
    CHECK(transact(&w) == RC_ERR_PARAM);

    begin(&w, b, sizeof b, RC_MSG_SET_TELEMETRY); /* 1 byte short */
    rc_w_u8(&w, 5);
    CHECK(transact(&w) == RC_ERR_PARAM);

    begin(&w, b, sizeof b, RC_MSG_PROFILE_CMD); /* FOOT_TARGETS with wrong length */
    rc_w_u8(&w, RC_LEGGED_CMD_FOOT_TARGETS);
    rc_w_u8(&w, 1);
    rc_w_u8(&w, 0);
    rc_w_f32(&w, 0.1f);
    CHECK(transact(&w) == RC_ERR_PARAM);
    CHECK(robot.state == RC_STATE_ENABLED); /* bad commands do not change the state */
}

static void tc_com_007(void)
{
    setup();
    CHECK(rc_core_init(&robot, &hexapod_desc) == RC_OK);
    const uint8_t one = RC_MSG_PING; /* 1-byte payload: missing seq */
    uint8_t f[16];
    size_t n = rc_frame_encode(&one, 1, f, sizeof f);
    host_send_raw(f, n);
    rc_core_poll_comm(&robot);
    host_collect();
    CHECK(msg_count() == 0);
    CHECK(robot.rx_frames_ok == 1); /* frame has a valid CRC but is ignored */
}

const tc_entry_t tc_config_comm[] = {
    {"TC-CFG-001", "Init with the sample config: DISABLED, no power output", tc_cfg_001},
    {"TC-CFG-002", "Reject invalid configs (actuator, mode, limits, rates...)", tc_cfg_002},
    {"TC-CFG-003", "Missing HAL or HAL missing a required function -> RC_ERR_HW", tc_cfg_003},
    {"TC-CFG-004", "Profile validates its own configuration", tc_cfg_004},
    {"TC-CFG-005", "SET/GET_JOINT_CALIB: applied when not ENABLED, atomic, validated, read back", tc_cfg_005},
    {"TC-COM-001", "PING/PONG, PING refreshes the command watchdog", tc_com_001},
    {"TC-COM-002", "GET_INFO returns INFO + JOINT_INFO with correct contents", tc_com_002},
    {"TC-COM-003", "Unsupported command/profile command -> UNSUPPORTED", tc_com_003},
    {"TC-COM-004", "Bad frames are counted, the receiver resynchronises", tc_com_004},
    {"TC-COM-005", "Oversized frames are dropped, no buffer overflow", tc_com_005},
    {"TC-COM-006", "Wrong body length -> PARAM, state unchanged", tc_com_006},
    {"TC-COM-007", "Payload missing seq is ignored, no reply", tc_com_007},
};
const size_t tc_config_comm_n = RC_ARRAY_LEN(tc_config_comm);
