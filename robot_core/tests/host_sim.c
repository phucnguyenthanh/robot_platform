/**
 * @file host_sim.c
 */
#include "host_sim.h"

#include <string.h>

#include "tc.h"

rc_robot_t robot;
int g_updates;
static uint8_t g_seq;
static msg_t g_msgs[256];
static int g_nmsgs;

void setup(void)
{
    sim_reset();
    rc_posix_use_fake_clock(true);
    rc_hal_register(&rc_sim_hal);
    g_seq = 0;
    g_nmsgs = 0;
    g_updates = 0;
}

void dd_setup(void)
{
    setup();
    sim_gpio[DIFFDRIVE_ESTOP_PIN] = true; /* active low: true = not pressed */
    float cps = 30.0f * 1320.0f / (2.0f * 3.14159265f);
    sim_motor_link(0, 0, 0, cps);
    sim_motor_link(1, 1, 1, cps);
    CHECK(rc_core_init(&robot, &diffdrive_desc) == RC_OK);
}

void begin(rc_writer_t *w, uint8_t *buf, size_t cap, uint8_t type)
{
    rc_writer_init(w, buf, cap);
    rc_w_u8(w, type);
    rc_w_u8(w, ++g_seq);
}

void host_send(const rc_writer_t *w)
{
    uint8_t f[RC_MAX_FRAME];
    size_t n = rc_frame_encode(w->buf, w->len, f, sizeof f);
    sim_rx_push(f, n);
}

void host_send_raw(const uint8_t *data, size_t len)
{
    sim_rx_push(data, len);
}

void host_collect(void)
{
    static uint8_t acc[RC_MAX_FRAME];
    static size_t acc_len;
    uint8_t buf[512];
    size_t n;
    g_nmsgs = 0;
    while ((n = sim_tx_take(buf, sizeof buf)) > 0) {
        for (size_t i = 0; i < n; i++) {
            if (buf[i] != 0) {
                if (acc_len < sizeof acc) {
                    acc[acc_len++] = buf[i];
                }
                continue;
            }
            if (g_nmsgs < (int)RC_ARRAY_LEN(g_msgs)) {
                msg_t *m = &g_msgs[g_nmsgs];
                m->len = rc_frame_decode(acc, acc_len, m->d, sizeof m->d);
                if (m->len > 0) {
                    g_nmsgs++;
                }
            }
            acc_len = 0;
        }
    }
}

int msg_count(void)
{
    return g_nmsgs;
}

const msg_t *msg_at(int i)
{
    return (i >= 0 && i < g_nmsgs) ? &g_msgs[i] : NULL;
}

const msg_t *find_msg(uint8_t type)
{
    for (int i = 0; i < g_nmsgs; i++) {
        if (g_msgs[i].d[0] == type) {
            return &g_msgs[i];
        }
    }
    return NULL;
}

int count_msg(uint8_t type)
{
    int c = 0;
    for (int i = 0; i < g_nmsgs; i++) {
        c += (g_msgs[i].d[0] == type);
    }
    return c;
}

int transact(const rc_writer_t *w)
{
    host_send(w);
    rc_core_poll_comm(&robot);
    host_collect();
    const msg_t *ack = find_msg(RC_MSG_ACK);
    if (!ack) {
        return 99;
    }
    CHECK(ack->d[1] == w->buf[1] && ack->d[2] == w->buf[1]); /* seq header + seq_echo */
    return (int8_t)ack->d[3];
}

int cmd_simple(uint8_t type)
{
    uint8_t b[16];
    rc_writer_t w;
    begin(&w, b, sizeof b, type);
    return transact(&w);
}

int cmd_enable(bool on)
{
    uint8_t b[16];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_ENABLE);
    rc_w_u8(&w, on ? 1 : 0);
    return transact(&w);
}

int cmd_joint(uint8_t j, rc_cmd_mode_t mode, float v)
{
    uint8_t b[32];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_JOINT_TARGETS);
    rc_w_u8(&w, 1);
    rc_w_u8(&w, j);
    rc_w_u8(&w, (uint8_t)mode);
    rc_w_f32(&w, v);
    return transact(&w);
}

int cmd_twist(float v, float wz)
{
    uint8_t b[32];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_PROFILE_CMD);
    rc_w_u8(&w, RC_DIFF_CMD_TWIST);
    rc_w_f32(&w, v);
    rc_w_f32(&w, wz);
    return transact(&w);
}

int cmd_foot(uint8_t leg, float x, float y, float z)
{
    uint8_t b[32];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_PROFILE_CMD);
    rc_w_u8(&w, RC_LEGGED_CMD_FOOT_TARGETS);
    rc_w_u8(&w, 1);
    rc_w_u8(&w, leg);
    rc_w_f32(&w, x);
    rc_w_f32(&w, y);
    rc_w_f32(&w, z);
    return transact(&w);
}

int cmd_ping(void)
{
    uint8_t b[8];
    rc_writer_t w;
    begin(&w, b, sizeof b, RC_MSG_PING);
    host_send(&w);
    rc_core_poll_comm(&robot);
    host_collect();
    const msg_t *p = find_msg(RC_MSG_PONG);
    return (p && p->d[1] == w.buf[1]) ? 0 : -1;
}

void ticks(int n)
{
    float dt = 1.0f / (float)robot.desc->control_hz;
    uint32_t us = 1000000u / robot.desc->control_hz;
    for (int i = 0; i < n; i++) {
        rc_posix_advance_us(us);
        sim_step(dt);
        rc_core_control_tick(&robot, dt);
    }
}

uint32_t servo_us_for(float act)
{
    float ratio = (act + 1.5707963f) / 3.14159265f;
    return (uint32_t)(500.0f + ratio * 2000.0f + 0.5f);
}

/* ------------------------------------------------------------------ */
/* Small configurations                                                */
/* ------------------------------------------------------------------ */
static void count_update(rc_robot_t *r, float dt)
{
    RC_UNUSED(r);
    RC_UNUSED(dt);
    g_updates++;
}
static const rc_profile_t counting_profile = {"count", NULL, NULL, count_update, NULL};

static const rc_servo_pwm_cfg_t m_sc = {0, 500, 2500, -1.5f, 1.5f};
static const rc_servo_pwm_cfg_t m_sc1 = {1, 500, 2500, -1.5f, 1.5f};
static rc_servo_pwm_priv_t m_sp[2];
static rc_actuator_t m_sacts[2];
static rc_joint_desc_t m_sj[2];
static rc_robot_desc_t m_sd;

rc_robot_desc_t *mini_servo(void)
{
    m_sacts[0] = (rc_actuator_t){&rc_servo_pwm_ops, &m_sc, &m_sp[0]};
    m_sacts[1] = (rc_actuator_t){&rc_servo_pwm_ops, &m_sc1, &m_sp[1]};
    m_sj[0] = (rc_joint_desc_t){"a", 0, RC_MODE_POSITION, 1, 0.0f, -1.0f, 1.0f, 2.0f, 0.0f};
    m_sj[1] = (rc_joint_desc_t){"b", 1, RC_MODE_POSITION, 1, 0.0f, -1.0f, 1.0f, 2.0f, 0.0f};
    memset(&m_sd, 0, sizeof m_sd);
    m_sd.name = "mini";
    m_sd.control_hz = 100;
    m_sd.actuators = m_sacts;
    m_sd.num_actuators = 2;
    m_sd.joints = m_sj;
    m_sd.num_joints = 2;
    m_sd.profile = &counting_profile;
    m_sd.estop_pin = -1;
    return &m_sd;
}

static const rc_dc_motor_cfg_t m_dc_cfg = {
    .pwm_ch = 0, .dir_pin = 0, .dir_pin2 = RC_NO_PIN, .enc_ch = 0, .invert_encoder = false,
    .counts_per_unit = 100.0f, .max_vel = 10.0f, .vel_kp = 0.05f, .vel_ki = 0.5f,
    .pos_kp = 5.0f, .vel_filter = 0.5f,
};
static rc_dc_motor_priv_t m_dc_priv;
static rc_actuator_t m_dc_act;
static rc_joint_desc_t m_dc_j;
static rc_robot_desc_t m_dc_d;

rc_robot_desc_t *mini_dc(void)
{
    m_dc_act = (rc_actuator_t){&rc_dc_motor_ops, &m_dc_cfg, &m_dc_priv};
    m_dc_j = (rc_joint_desc_t){"m", 0, RC_MODE_POSITION, 1, 0.0f, -3.0f, 3.0f, 8.0f, 0.0f};
    memset(&m_dc_d, 0, sizeof m_dc_d);
    m_dc_d.name = "dc1";
    m_dc_d.control_hz = 100;
    m_dc_d.actuators = &m_dc_act;
    m_dc_d.num_actuators = 1;
    m_dc_d.joints = &m_dc_j;
    m_dc_d.num_joints = 1;
    m_dc_d.estop_pin = -1;
    sim_motor_link(0, 0, 0, 10.0f * 100.0f); /* duty 100% = max_vel * counts_per_unit */
    return &m_dc_d;
}
