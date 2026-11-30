/**
 * @file rc_core.c
 * @brief Control core: safety state machine, control loop, command handling, telemetry.
 *
 * Locking convention: public rc_core_*() functions take rc_osal_lock(); static *_locked()
 * functions assume the lock is ALREADY held. All sends happen while holding the lock, so
 * tx_payload/tx_frame are never written by two tasks at once.
 */
#include "rc/rc_core.h"

#include <math.h>
#include <string.h>

#include "rc/rc_hal.h"
#include "rc/rc_osal.h"
#include "rc/rc_protocol.h"

/* ------------------------------------------------------------------ */
/* Utilities                                                           */
/* ------------------------------------------------------------------ */
static inline const rc_joint_desc_t *jdesc(const rc_robot_t *r, uint8_t j)
{
    return &r->desc->joints[j];
}

static inline rc_actuator_t *jact(const rc_robot_t *r, uint8_t j)
{
    return &r->desc->actuators[r->desc->joints[j].actuator];
}

static inline float jdir(const rc_joint_desc_t *d)
{
    return (d->direction < 0) ? -1.0f : 1.0f;
}

static uint32_t uptime_ms(void)
{
    return (uint32_t)(rc_osal_time_us() / 1000u);
}

static bool estop_pressed(const rc_robot_t *r)
{
    const rc_robot_desc_t *d = r->desc;
    const rc_hal_t *h = rc_hal();
    if (d->estop_pin < 0 || !h || !h->gpio_read) {
        return false;
    }
    bool level = h->gpio_read((uint8_t)d->estop_pin);
    return d->estop_active_low ? !level : level;
}

/* ------------------------------------------------------------------ */
/* Sending messages                                                    */
/* ------------------------------------------------------------------ */
static void begin_msg(rc_robot_t *r, rc_writer_t *w, uint8_t type, uint8_t seq)
{
    rc_writer_init(w, r->tx_payload, sizeof r->tx_payload);
    rc_w_u8(w, type);
    rc_w_u8(w, seq);
}

static void send_msg(rc_robot_t *r, const rc_writer_t *w)
{
    const rc_hal_t *h = rc_hal();
    if (w->err || !h || !h->comm_write) {
        return;
    }
    size_t n = rc_frame_encode(w->buf, w->len, r->tx_frame, sizeof r->tx_frame);
    if (n > 0) {
        (void)h->comm_write(r->tx_frame, n);
    }
}

static void send_ack(rc_robot_t *r, uint8_t seq, rc_err_t err)
{
    rc_writer_t w;
    begin_msg(r, &w, RC_MSG_ACK, seq);
    rc_w_u8(&w, seq);
    rc_w_u8(&w, (uint8_t)(int8_t)err);
    send_msg(r, &w);
}

static void send_status(rc_robot_t *r, uint8_t seq)
{
    rc_writer_t w;
    begin_msg(r, &w, RC_MSG_STATUS, seq);
    rc_w_u8(&w, (uint8_t)r->state);
    rc_w_u16(&w, r->faults);
    rc_w_u32(&w, r->rx_frames_ok);
    rc_w_u32(&w, r->rx_frames_bad);
    send_msg(r, &w);
}

static void send_joint_state(rc_robot_t *r, uint8_t seq)
{
    rc_writer_t w;
    begin_msg(r, &w, RC_MSG_JOINT_STATE, seq);
    rc_w_u32(&w, uptime_ms());
    rc_w_u8(&w, r->desc->num_joints);
    for (uint8_t j = 0; j < r->desc->num_joints; j++) {
        rc_w_f32(&w, r->joint[j].state.position);
        rc_w_f32(&w, r->joint[j].state.velocity);
    }
    send_msg(r, &w);
}

static void send_sensors(rc_robot_t *r, uint8_t seq)
{
    float vals[RC_MAX_SENSOR_VALUES];
    for (uint8_t i = 0; i < r->desc->num_sensors; i++) {
        rc_sensor_t *s = &r->desc->sensors[i];
        uint8_t k = s->ops->read(s, vals, RC_MAX_SENSOR_VALUES);
        if (k > RC_MAX_SENSOR_VALUES) {
            k = RC_MAX_SENSOR_VALUES;
        }
        rc_writer_t w;
        begin_msg(r, &w, RC_MSG_SENSOR_DATA, seq);
        rc_w_u32(&w, uptime_ms());
        rc_w_u8(&w, 1); /* one sensor per frame, to keep it simple */
        rc_w_u8(&w, i);
        rc_w_u8(&w, k);
        for (uint8_t n = 0; n < k; n++) {
            rc_w_f32(&w, vals[n]);
        }
        send_msg(r, &w);
    }
}

static void send_info(rc_robot_t *r, uint8_t seq)
{
    const rc_robot_desc_t *d = r->desc;
    rc_writer_t w;
    begin_msg(r, &w, RC_MSG_INFO, seq);
    rc_w_u8(&w, RC_PROTOCOL_VERSION);
    rc_w_u8(&w, d->num_joints);
    rc_w_u8(&w, d->num_sensors);
    rc_w_u16(&w, d->control_hz);
    rc_w_str(&w, d->name);
    rc_w_str(&w, d->profile ? d->profile->name : "none");
    send_msg(r, &w);

    for (uint8_t j = 0; j < d->num_joints; j++) {
        const rc_joint_desc_t *jd = jdesc(r, j);
        begin_msg(r, &w, RC_MSG_JOINT_INFO, seq);
        rc_w_u8(&w, j);
        rc_w_u8(&w, (uint8_t)r->joint[j].mode);
        rc_w_f32(&w, jd->min_pos);
        rc_w_f32(&w, jd->max_pos);
        rc_w_f32(&w, jd->max_vel);
        rc_w_str(&w, jd->name);
        send_msg(r, &w);
    }
}

/* ------------------------------------------------------------------ */
/* API for profiles                                                    */
/* ------------------------------------------------------------------ */
bool rc_robot_joint_in_limits(const rc_robot_t *r, uint8_t joint, float position)
{
    if (!r || !r->desc || joint >= r->desc->num_joints || !isfinite(position)) {
        return false;
    }
    const rc_joint_desc_t *jd = jdesc(r, joint);
    return position >= jd->min_pos && position <= jd->max_pos;
}

rc_err_t rc_robot_set_joint_target(rc_robot_t *r, uint8_t j, rc_cmd_mode_t mode, float value)
{
    if (!r || !r->desc || j >= r->desc->num_joints || (unsigned)mode >= RC_MODE_COUNT ||
        !isfinite(value)) {
        return RC_ERR_PARAM;
    }
    const rc_joint_desc_t *jd = jdesc(r, j);
    if (!(jact(r, j)->ops->modes & RC_MODE_BIT(mode))) {
        return RC_ERR_UNSUPPORTED;
    }
    rc_joint_rt_t *rt = &r->joint[j];
    if (mode != rt->mode) {
        /* Mode change: initialise the setpoint from the current state to avoid a jump */
        rt->mode = mode;
        rt->setpoint = (mode == RC_MODE_POSITION)
                           ? rc_clampf(rt->state.position, jd->min_pos, jd->max_pos)
                           : 0.0f;
    }
    switch (mode) {
    case RC_MODE_POSITION: value = rc_clampf(value, jd->min_pos, jd->max_pos); break;
    case RC_MODE_VELOCITY: value = rc_clampf(value, -jd->max_vel, jd->max_vel); break;
    default: value = rc_clampf(value, -1.0f, 1.0f); break;
    }
    rt->target = value;
    return RC_OK;
}

/* ------------------------------------------------------------------ */
/* State machine                                                       */
/* ------------------------------------------------------------------ */
static void disable_actuators(rc_robot_t *r)
{
    for (uint8_t i = 0; i < r->desc->num_actuators; i++) {
        rc_actuator_t *a = &r->desc->actuators[i];
        (void)a->ops->enable(a, false);
    }
}

/** Soft stop: velocity/effort to 0, position joints hold where they are. */
static void safe_stop_targets(rc_robot_t *r)
{
    const rc_profile_t *p = r->desc->profile;
    if (p && p->on_stop) {
        p->on_stop(r);
    }
    for (uint8_t j = 0; j < r->desc->num_joints; j++) {
        rc_joint_rt_t *rt = &r->joint[j];
        rt->target = (rt->mode == RC_MODE_POSITION) ? rt->setpoint : 0.0f;
    }
}

static void estop_locked(rc_robot_t *r, uint16_t fault)
{
    r->faults |= fault;
    if (r->state == RC_STATE_ENABLED) {
        safe_stop_targets(r);
    }
    disable_actuators(r);
    r->state = RC_STATE_FAULT;
    send_status(r, r->tx_seq++);
}

static rc_err_t enable_locked(rc_robot_t *r, bool on)
{
    const rc_robot_desc_t *d = r->desc;
    if (!on) {
        if (r->state == RC_STATE_ENABLED) {
            safe_stop_targets(r);
            r->state = RC_STATE_DISABLED;
        }
        disable_actuators(r);
        return RC_OK;
    }
    if (r->state == RC_STATE_FAULT) {
        return RC_ERR_STATE;
    }
    if (r->state == RC_STATE_ENABLED) {
        return RC_OK;
    }
    if (estop_pressed(r)) {
        estop_locked(r, RC_FAULT_ESTOP_HW);
        return RC_ERR_STATE;
    }
    /* Initialise setpoints: joints that can read their position start from the real position,
       open-loop joints (RC servos) go to home. */
    for (uint8_t j = 0; j < d->num_joints; j++) {
        const rc_joint_desc_t *jd = jdesc(r, j);
        rc_joint_rt_t *rt = &r->joint[j];
        if (rt->mode == RC_MODE_POSITION) {
            float start = jd->home;
            if (jact(r, j)->ops->read) {
                start = rc_clampf(rt->state.position, jd->min_pos, jd->max_pos);
            }
            rt->setpoint = start;
            rt->target = start;
        } else {
            rt->setpoint = 0.0f;
            rt->target = 0.0f;
        }
    }
    for (uint8_t i = 0; i < d->num_actuators; i++) {
        rc_actuator_t *a = &d->actuators[i];
        if (a->ops->enable(a, true) != RC_OK) {
            disable_actuators(r);
            r->faults |= RC_FAULT_DRIVER;
            r->state = RC_STATE_FAULT;
            return RC_ERR_HW;
        }
    }
    r->state = RC_STATE_ENABLED;
    r->timed_out = false;
    r->faults &= (uint16_t)~RC_FAULT_CMD_TIMEOUT;
    r->last_cmd_us = rc_osal_time_us();
    return RC_OK;
}

static rc_err_t clear_faults_locked(rc_robot_t *r)
{
    if (estop_pressed(r)) {
        return RC_ERR_STATE;
    }
    r->faults = 0;
    r->timed_out = false;
    if (r->state == RC_STATE_FAULT) {
        r->state = RC_STATE_DISABLED;
    }
    return RC_OK;
}

/** Record that the host is alive. With the HOLD policy, automatically leave the command-loss state. */
static void touch_cmd(rc_robot_t *r)
{
    r->last_cmd_us = rc_osal_time_us();
    if (r->timed_out && r->desc->timeout_policy == RC_TIMEOUT_HOLD) {
        r->timed_out = false;
        r->faults &= (uint16_t)~RC_FAULT_CMD_TIMEOUT;
    }
}

/* ------------------------------------------------------------------ */
/* Control loop                                                        */
/* ------------------------------------------------------------------ */
static void update_setpoint(rc_joint_rt_t *rt, const rc_joint_desc_t *jd, float dt)
{
    switch (rt->mode) {
    case RC_MODE_POSITION: {
        /* Rate limit: move towards the target by at most max_vel*dt per cycle */
        float step = jd->max_vel * dt;
        float err = rc_clampf(rt->target - rt->setpoint, -step, step);
        rt->setpoint = rc_clampf(rt->setpoint + err, jd->min_pos, jd->max_pos);
        break;
    }
    case RC_MODE_VELOCITY:
        rt->setpoint = rc_clampf(rt->target, -jd->max_vel, jd->max_vel);
        break;
    default:
        rt->setpoint = rc_clampf(rt->target, -1.0f, 1.0f);
        break;
    }
}

static void control_tick_locked(rc_robot_t *r, float dt)
{
    const rc_robot_desc_t *d = r->desc;
    uint64_t now = rc_osal_time_us();

    if (!(dt > 0.0f)) {
        dt = 1.0f / (float)d->control_hz;
    }
    if (dt > 0.1f) { /* avoid a large jump after a stall/debug break */
        dt = 0.1f;
    }

    /* 1. Physical emergency stop button */
    if (estop_pressed(r) && !(r->faults & RC_FAULT_ESTOP_HW)) {
        estop_locked(r, RC_FAULT_ESTOP_HW);
    }

    /* 2. Supervise command loss from the host */
    if (r->state == RC_STATE_ENABLED && d->cmd_timeout_ms > 0 && !r->timed_out &&
        (now - r->last_cmd_us) > (uint64_t)d->cmd_timeout_ms * 1000u) {
        r->timed_out = true;
        if (d->timeout_policy == RC_TIMEOUT_DISABLE) {
            estop_locked(r, RC_FAULT_CMD_TIMEOUT);
        } else {
            r->faults |= RC_FAULT_CMD_TIMEOUT;
            safe_stop_targets(r);
        }
    }

    /* 3. Profile (trajectory generation, gait...) */
    if (r->state == RC_STATE_ENABLED && d->profile && d->profile->update) {
        d->profile->update(r, dt);
    }

    /* 4. Each joint: setpoint -> actuator -> read state */
    for (uint8_t j = 0; j < d->num_joints; j++) {
        const rc_joint_desc_t *jd = jdesc(r, j);
        rc_joint_rt_t *rt = &r->joint[j];
        rc_actuator_t *a = jact(r, j);
        const float dir = rt->direction;

        if (r->state == RC_STATE_ENABLED) {
            update_setpoint(rt, jd, dt);
            float out = dir * rt->setpoint;
            if (rt->mode == RC_MODE_POSITION) {
                out += rt->offset;
            }
            if (a->ops->write(a, rt->mode, out) != RC_OK) {
                estop_locked(r, RC_FAULT_DRIVER);
            }
        }
        if (a->ops->update) {
            a->ops->update(a, dt);
        }

        rc_joint_state_t s;
        if (a->ops->read && a->ops->read(a, &s) == RC_OK) {
            rt->state.position = dir * (s.position - rt->offset);
            rt->state.velocity = dir * s.velocity;
            rt->state.effort = dir * s.effort;
        } else if (rt->mode == RC_MODE_POSITION) {
            /* Open loop: estimate from the setpoint */
            float prev = rt->state.position;
            rt->state.position = rt->setpoint;
            rt->state.velocity = (rt->setpoint - prev) / dt;
        } else {
            rt->state.velocity = (r->state == RC_STATE_ENABLED && rt->mode == RC_MODE_VELOCITY)
                                     ? rt->setpoint
                                     : 0.0f;
        }
    }

    /* 5. Telemetry: fixed schedule (last += period) with a tolerance of half a control period,
          so tick jitter does not skip beats (25 Hz on a 50 Hz loop must come out at exactly 25 Hz). */
    if (r->telemetry_hz > 0) {
        uint64_t period = 1000000u / r->telemetry_hz;
        uint64_t half_tick = 500000u / d->control_hz;
        if (now + half_tick - r->last_telemetry_us >= period) {
            r->last_telemetry_us += period;
            if (now > r->last_telemetry_us + period) { /* fell too far behind (rate just changed...) */
                r->last_telemetry_us = now;
            }
            uint8_t seq = r->tx_seq++;
            send_joint_state(r, seq);
            send_status(r, seq);
            send_sensors(r, seq);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Command handling                                                    */
/* ------------------------------------------------------------------ */
static rc_err_t handle_joint_targets(rc_robot_t *r, rc_reader_t *rd)
{
    if (r->state != RC_STATE_ENABLED) {
        return RC_ERR_STATE;
    }
    uint8_t n = rc_r_u8(rd);
    if (rd->err || n > RC_MAX_JOINTS || rc_r_remaining(rd) != (size_t)n * 6u) {
        return RC_ERR_PARAM;
    }
    /* Validate everything first, apply afterwards: the command is either fully valid or does nothing */
    uint8_t idx[RC_MAX_JOINTS];
    uint8_t mode[RC_MAX_JOINTS];
    float val[RC_MAX_JOINTS];
    for (uint8_t i = 0; i < n; i++) {
        idx[i] = rc_r_u8(rd);
        mode[i] = rc_r_u8(rd);
        val[i] = rc_r_f32(rd);
        if (idx[i] >= r->desc->num_joints || mode[i] >= RC_MODE_COUNT || !isfinite(val[i])) {
            return RC_ERR_PARAM;
        }
        if (!(jact(r, idx[i])->ops->modes & RC_MODE_BIT(mode[i]))) {
            return RC_ERR_UNSUPPORTED;
        }
    }
    for (uint8_t i = 0; i < n; i++) {
        (void)rc_robot_set_joint_target(r, idx[i], (rc_cmd_mode_t)mode[i], val[i]);
    }
    return RC_OK;
}

/**
 * SET_JOINT_CALIB: replace direction/offset of some joints (RAM only).
 * Atomic like JOINT_TARGETS. Refused while ENABLED, because a new offset moves the actuator output
 * at once; a command that changes nothing is accepted in any state so a host can re-apply its
 * calibration on every (re)connect without first disabling the robot.
 */
static rc_err_t handle_set_calib(rc_robot_t *r, rc_reader_t *rd)
{
    uint8_t n = rc_r_u8(rd);
    if (rd->err || n == 0 || n > RC_MAX_JOINTS || rc_r_remaining(rd) != (size_t)n * 6u) {
        return RC_ERR_PARAM;
    }
    uint8_t idx[RC_MAX_JOINTS];
    float dir[RC_MAX_JOINTS];
    float off[RC_MAX_JOINTS];
    bool changed = false;
    for (uint8_t i = 0; i < n; i++) {
        idx[i] = rc_r_u8(rd);
        int8_t d = (int8_t)rc_r_u8(rd);
        off[i] = rc_r_f32(rd);
        if (idx[i] >= r->desc->num_joints || (d != 1 && d != -1) || !isfinite(off[i])) {
            return RC_ERR_PARAM;
        }
        dir[i] = (float)d;
        const rc_joint_rt_t *rt = &r->joint[idx[i]];
        changed = changed || rt->direction != dir[i] || rt->offset != off[i];
    }
    if (changed && r->state == RC_STATE_ENABLED) {
        return RC_ERR_STATE;
    }
    for (uint8_t i = 0; i < n; i++) {
        r->joint[idx[i]].direction = dir[i];
        r->joint[idx[i]].offset = off[i];
    }
    return RC_OK;
}

static void send_calib(rc_robot_t *r, uint8_t seq)
{
    rc_writer_t w;
    begin_msg(r, &w, RC_MSG_JOINT_CALIB, seq);
    rc_w_u8(&w, r->desc->num_joints);
    for (uint8_t j = 0; j < r->desc->num_joints; j++) {
        rc_w_u8(&w, (uint8_t)(int8_t)(r->joint[j].direction < 0.0f ? -1 : 1));
        rc_w_f32(&w, r->joint[j].offset);
    }
    send_msg(r, &w);
}

static void handle_locked(rc_robot_t *r, const uint8_t *p, size_t len)
{
    rc_reader_t rd;
    rc_reader_init(&rd, p, len);
    uint8_t type = rc_r_u8(&rd);
    uint8_t seq = rc_r_u8(&rd);
    if (rd.err) {
        return;
    }
    const rc_robot_desc_t *d = r->desc;
    rc_err_t err = RC_OK;
    bool ack = true;

    switch (type) {
    case RC_MSG_PING: {
        touch_cmd(r);
        rc_writer_t w;
        begin_msg(r, &w, RC_MSG_PONG, seq);
        rc_w_u8(&w, RC_PROTOCOL_VERSION);
        rc_w_u32(&w, uptime_ms());
        send_msg(r, &w);
        ack = false;
        break;
    }
    case RC_MSG_ENABLE: {
        uint8_t on = rc_r_u8(&rd);
        if (rd.err) {
            err = RC_ERR_PARAM;
            break;
        }
        err = enable_locked(r, on != 0);
        break;
    }
    case RC_MSG_JOINT_TARGETS:
        err = handle_joint_targets(r, &rd);
        if (err == RC_OK) {
            touch_cmd(r);
        }
        break;
    case RC_MSG_PROFILE_CMD: {
        uint8_t cmd = rc_r_u8(&rd);
        if (rd.err) {
            err = RC_ERR_PARAM;
        } else if (!d->profile || !d->profile->on_command) {
            err = RC_ERR_UNSUPPORTED;
        } else if (r->state != RC_STATE_ENABLED) {
            err = RC_ERR_STATE;
        } else {
            err = d->profile->on_command(r, cmd, rd.buf + rd.pos, rc_r_remaining(&rd));
            if (err == RC_OK) {
                touch_cmd(r);
            }
        }
        break;
    }
    case RC_MSG_SET_TELEMETRY: {
        uint16_t hz = rc_r_u16(&rd);
        if (rd.err) {
            err = RC_ERR_PARAM;
        } else if (hz > d->control_hz) {
            err = RC_ERR_RANGE;
        } else {
            r->telemetry_hz = hz;
            r->last_telemetry_us = rc_osal_time_us();
        }
        break;
    }
    case RC_MSG_ESTOP:
        estop_locked(r, RC_FAULT_ESTOP_SW);
        break;
    case RC_MSG_CLEAR_FAULT:
        err = clear_faults_locked(r);
        break;
    case RC_MSG_GET_INFO:
        send_info(r, seq);
        ack = false;
        break;
    case RC_MSG_SET_JOINT_CALIB:
        err = handle_set_calib(r, &rd);
        break;
    case RC_MSG_GET_JOINT_CALIB:
        send_calib(r, seq);
        ack = false;
        break;
    default:
        err = RC_ERR_UNSUPPORTED;
        break;
    }
    if (ack) {
        send_ack(r, seq, err);
    }
}

/* ------------------------------------------------------------------ */
/* API public                                                          */
/* ------------------------------------------------------------------ */
static rc_err_t validate(const rc_robot_desc_t *d)
{
    if (d->control_hz == 0 || d->telemetry_hz > d->control_hz || d->num_joints > RC_MAX_JOINTS || d->num_sensors > RC_MAX_SENSORS ||
        (d->num_joints && !d->joints) || (d->num_actuators && !d->actuators) ||
        (d->num_sensors && !d->sensors)) {
        return RC_ERR_PARAM;
    }
    for (uint8_t i = 0; i < d->num_actuators; i++) {
        const rc_actuator_ops_t *o = d->actuators[i].ops;
        if (!o || !o->init || !o->enable || !o->write || o->modes == 0) {
            return RC_ERR_PARAM;
        }
    }
    for (uint8_t i = 0; i < d->num_sensors; i++) {
        if (!d->sensors[i].ops || !d->sensors[i].ops->read) {
            return RC_ERR_PARAM;
        }
    }
    for (uint8_t j = 0; j < d->num_joints; j++) {
        const rc_joint_desc_t *jd = &d->joints[j];
        if (jd->actuator >= d->num_actuators || jd->mode >= RC_MODE_COUNT ||
            !(jd->min_pos <= jd->max_pos) || !(jd->max_vel > 0.0f) || jd->home < jd->min_pos ||
            jd->home > jd->max_pos) {
            return RC_ERR_PARAM;
        }
        if (!(d->actuators[jd->actuator].ops->modes & RC_MODE_BIT(jd->mode))) {
            return RC_ERR_UNSUPPORTED;
        }
        for (uint8_t k = 0; k < j; k++) { /* each actuator belongs to only one joint */
            if (d->joints[k].actuator == jd->actuator) {
                return RC_ERR_PARAM;
            }
        }
    }
    return RC_OK;
}

rc_err_t rc_core_init(rc_robot_t *r, const rc_robot_desc_t *desc)
{
    if (!r || !desc) {
        return RC_ERR_PARAM;
    }
    if (!rc_hal()) {
        return RC_ERR_HW;
    }
    rc_err_t err = validate(desc);
    if (err != RC_OK) {
        return err;
    }

    memset(r, 0, sizeof *r);
    r->desc = desc;
    r->state = RC_STATE_DISABLED;
    r->telemetry_hz = desc->telemetry_hz;

    for (uint8_t i = 0; i < desc->num_actuators; i++) {
        rc_actuator_t *a = &desc->actuators[i];
        if (a->ops->init(a) != RC_OK) {
            return RC_ERR_HW;
        }
        (void)a->ops->enable(a, false);
    }
    for (uint8_t i = 0; i < desc->num_sensors; i++) {
        rc_sensor_t *s = &desc->sensors[i];
        if (s->ops->init && s->ops->init(s) != RC_OK) {
            return RC_ERR_HW;
        }
    }
    for (uint8_t j = 0; j < desc->num_joints; j++) {
        const rc_joint_desc_t *jd = &desc->joints[j];
        rc_joint_rt_t *rt = &r->joint[j];
        rt->mode = jd->mode;
        rt->direction = jdir(jd);
        rt->offset = jd->offset;
        rt->target = rt->setpoint = (jd->mode == RC_MODE_POSITION) ? jd->home : 0.0f;
        rt->state.position = (jd->mode == RC_MODE_POSITION) ? jd->home : 0.0f;
    }
    if (desc->profile && desc->profile->init) {
        err = desc->profile->init(r);
        if (err != RC_OK) {
            return err;
        }
    }

    uint64_t now = rc_osal_time_us();
    r->last_tick_us = now;
    r->next_tick_us = now + 1000000u / desc->control_hz;
    r->last_telemetry_us = now;
    r->last_cmd_us = now;
    return RC_OK;
}

void rc_core_poll_comm(rc_robot_t *r)
{
    const rc_hal_t *h = rc_hal();
    if (!r || !r->desc || !h || !h->comm_read) {
        return;
    }
    uint8_t chunk[RC_COMM_CHUNK];
    for (int iter = 0; iter < 8; iter++) { /* bounded so it never hogs the CPU */
        size_t n = h->comm_read(chunk, sizeof chunk);
        if (n == 0) {
            break;
        }
        for (size_t i = 0; i < n; i++) {
            uint8_t b = chunk[i];
            if (b != 0x00) {
                if (r->rx_len < sizeof r->rx_buf) {
                    r->rx_buf[r->rx_len++] = b;
                } else {
                    r->rx_overflow = true;
                }
                continue;
            }
            /* 0x00 = end of frame */
            if (r->rx_overflow) {
                r->rx_frames_bad++;
            } else if (r->rx_len > 0) {
                int pl = rc_frame_decode(r->rx_buf, r->rx_len, r->rx_buf, sizeof r->rx_buf);
                if (pl > 0) {
                    r->rx_frames_ok++;
                    rc_core_handle_payload(r, r->rx_buf, (size_t)pl);
                } else {
                    r->rx_frames_bad++;
                }
            }
            r->rx_len = 0;
            r->rx_overflow = false;
        }
    }
}

void rc_core_handle_payload(rc_robot_t *r, const uint8_t *payload, size_t len)
{
    if (!r || !r->desc || !payload) {
        return;
    }
    rc_osal_lock();
    handle_locked(r, payload, len);
    rc_osal_unlock();
}

void rc_core_control_tick(rc_robot_t *r, float dt)
{
    if (!r || !r->desc) {
        return;
    }
    rc_osal_lock();
    control_tick_locked(r, dt);
    rc_osal_unlock();
}

void rc_core_spin_once(rc_robot_t *r)
{
    if (!r || !r->desc) {
        return;
    }
    rc_core_poll_comm(r);
    uint64_t now = rc_osal_time_us();
    if (now < r->next_tick_us) {
        return;
    }
    uint32_t period = 1000000u / r->desc->control_hz;
    float dt = (float)(now - r->last_tick_us) * 1e-6f;
    r->last_tick_us = now;
    r->next_tick_us += period;
    if (now > r->next_tick_us + period) { /* far too late: skip, do not run a burst of ticks */
        r->next_tick_us = now + period;
    }
    rc_core_control_tick(r, dt);
}

void rc_core_control_loop(rc_robot_t *r)
{
    uint32_t period = 1000000u / r->desc->control_hz;
    uint64_t next = rc_osal_time_us();
    uint64_t last = next;
    for (;;) {
        rc_osal_sleep_until(&next, period);
        uint64_t now = rc_osal_time_us();
        float dt = (float)(now - last) * 1e-6f;
        last = now;
        rc_core_control_tick(r, dt);
    }
}

void rc_core_comm_loop(rc_robot_t *r)
{
    for (;;) {
        rc_core_poll_comm(r);
        rc_osal_sleep_ms(1);
    }
}

rc_err_t rc_core_enable(rc_robot_t *r, bool on)
{
    if (!r || !r->desc) {
        return RC_ERR_PARAM;
    }
    rc_osal_lock();
    rc_err_t err = enable_locked(r, on);
    rc_osal_unlock();
    return err;
}

void rc_core_estop(rc_robot_t *r, uint16_t fault)
{
    if (!r || !r->desc) {
        return;
    }
    rc_osal_lock();
    estop_locked(r, fault);
    rc_osal_unlock();
}

rc_err_t rc_core_clear_faults(rc_robot_t *r)
{
    if (!r || !r->desc) {
        return RC_ERR_PARAM;
    }
    rc_osal_lock();
    rc_err_t err = clear_faults_locked(r);
    rc_osal_unlock();
    return err;
}
