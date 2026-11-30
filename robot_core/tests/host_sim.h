/**
 * @file host_sim.h
 * @brief Test utilities: fake "host" that sends/receives frames, sample robot fixtures.
 */
#ifndef HOST_SIM_H
#define HOST_SIM_H

#include "../examples/diffdrive/diffdrive_config.h"
#include "../examples/hexapod/hexapod_config.h"
#include "rc/rc_core.h"
#include "rc/rc_drivers.h"
#include "rc/rc_osal.h"
#include "rc/rc_profiles.h"
#include "rc/rc_protocol.h"
#include "rc_port_posix.h"

typedef struct {
    uint8_t d[RC_MAX_FRAME];
    int len;
} msg_t;

extern rc_robot_t robot;
extern int g_updates; /* number of times the "count" profile's update() was called */

/** Reset the simulated HAL, enable the fake clock, register the HAL. */
void setup(void);
/** setup() + differential drive (E-stop released, 2 simulated motors) + rc_core_init. */
void dd_setup(void);

void begin(rc_writer_t *w, uint8_t *buf, size_t cap, uint8_t type);
void host_send(const rc_writer_t *w);
void host_send_raw(const uint8_t *data, size_t len);
/** Read every frame the MCU has sent (clears the previous list). */
void host_collect(void);
int msg_count(void);
const msg_t *msg_at(int i);
const msg_t *find_msg(uint8_t type);
int count_msg(uint8_t type);

/** Send, let the MCU process it, return the error code in the ACK (99 = no ACK). */
int transact(const rc_writer_t *w);
int cmd_simple(uint8_t type);
int cmd_enable(bool on);
int cmd_joint(uint8_t j, rc_cmd_mode_t mode, float v);
int cmd_twist(float v, float wz);
int cmd_foot(uint8_t leg, float x, float y, float z);
int cmd_ping(void); /* returns 0 if a PONG with the right seq was received */

/** Run n control cycles; fake time advances by exactly 1/control_hz per cycle. */
void ticks(int n);

/** Expected pulse width of the sample servo (500..2500 µs for -pi/2..pi/2). */
uint32_t servo_us_for(float act);

/* Small configurations used by the tests */
rc_robot_desc_t *mini_servo(void); /* 2 servo joints, 100 Hz, profile counting update calls */
rc_robot_desc_t *mini_dc(void);    /* 1 DC motor with encoder, POSITION mode, 100 Hz */

#endif /* HOST_SIM_H */
