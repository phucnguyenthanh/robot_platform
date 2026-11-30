/**
 * @file dc_motor.c
 * @brief DC motor through an H-bridge, with or without an encoder.
 *
 *  rc_dc_motor_ops          : REQUIRES an encoder. Supports POSITION, VELOCITY (PI), EFFORT.
 *  rc_dc_motor_openloop_ops : no encoder. VELOCITY (duty = v/max_vel), EFFORT.
 */
#include "rc/rc_drivers.h"
#include "rc/rc_hal.h"

static void apply_duty(const rc_dc_motor_cfg_t *c, rc_dc_motor_priv_t *p, float duty)
{
    const rc_hal_t *h = rc_hal();
    duty = rc_clampf(duty, -1.0f, 1.0f);
    p->duty = duty;
    bool fwd = duty >= 0.0f;
    (void)h->gpio_write(c->dir_pin, fwd);
    if (c->dir_pin2 != RC_NO_PIN) {
        (void)h->gpio_write(c->dir_pin2, !fwd);
    }
    (void)h->pwm_set_duty(c->pwm_ch, rc_absf(duty));
}

static rc_err_t dc_init_common(rc_actuator_t *a, bool need_encoder)
{
    const rc_dc_motor_cfg_t *c = (const rc_dc_motor_cfg_t *)a->cfg;
    rc_dc_motor_priv_t *p = (rc_dc_motor_priv_t *)a->priv;
    const rc_hal_t *h = rc_hal();
    if (!c || !p || !(c->max_vel > 0.0f)) {
        return RC_ERR_PARAM;
    }
    if (!h || !h->pwm_set_duty || !h->gpio_write) {
        return RC_ERR_HW;
    }
    if (need_encoder) {
        if (c->enc_ch == RC_NO_PIN || !(c->counts_per_unit > 0.0f)) {
            return RC_ERR_PARAM;
        }
        if (!h->encoder_read) {
            return RC_ERR_HW;
        }
    }
    p->mode = RC_MODE_VELOCITY;
    p->target = p->pos = p->vel = p->integ = 0.0f;
    p->have_count = false;
    p->enabled = false;
    apply_duty(c, p, 0.0f);
    return RC_OK;
}

static rc_err_t dc_init(rc_actuator_t *a)
{
    return dc_init_common(a, true);
}

static rc_err_t dc_init_openloop(rc_actuator_t *a)
{
    return dc_init_common(a, false);
}

static rc_err_t dc_enable(rc_actuator_t *a, bool on)
{
    const rc_dc_motor_cfg_t *c = (const rc_dc_motor_cfg_t *)a->cfg;
    rc_dc_motor_priv_t *p = (rc_dc_motor_priv_t *)a->priv;
    p->enabled = on;
    p->integ = 0.0f;
    if (!on) {
        apply_duty(c, p, 0.0f);
    }
    return RC_OK;
}

static rc_err_t dc_write(rc_actuator_t *a, rc_cmd_mode_t mode, float value)
{
    rc_dc_motor_priv_t *p = (rc_dc_motor_priv_t *)a->priv;
    if (mode != p->mode) {
        p->integ = 0.0f;
        p->mode = mode;
    }
    p->target = value;
    return RC_OK;
}

static void dc_update(rc_actuator_t *a, float dt)
{
    const rc_dc_motor_cfg_t *c = (const rc_dc_motor_cfg_t *)a->cfg;
    rc_dc_motor_priv_t *p = (rc_dc_motor_priv_t *)a->priv;
    bool has_enc = (c->enc_ch != RC_NO_PIN) && (c->counts_per_unit > 0.0f);

    /* 1. Measure position/velocity (always runs, even when disabled) */
    if (has_enc && dt > 0.0f) {
        int32_t cnt = rc_hal()->encoder_read(c->enc_ch);
        if (c->invert_encoder) {
            cnt = -cnt;
        }
        if (!p->have_count) {
            p->last_count = cnt;
            p->have_count = true;
        }
        /* unsigned subtraction so 32-bit counter wrap-around is handled correctly */
        int32_t delta = (int32_t)((uint32_t)cnt - (uint32_t)p->last_count);
        p->last_count = cnt;
        float dpos = (float)delta / c->counts_per_unit;
        p->pos += dpos;
        float alpha = (c->vel_filter > 0.0f && c->vel_filter <= 1.0f) ? c->vel_filter : 1.0f;
        p->vel += alpha * (dpos / dt - p->vel);
    }

    if (!p->enabled) {
        return;
    }

    /* 2. Compute duty */
    float duty;
    if (p->mode == RC_MODE_EFFORT) {
        duty = p->target;
    } else {
        float vt = p->target;
        if (p->mode == RC_MODE_POSITION) {
            vt = rc_clampf(c->pos_kp * (p->target - p->pos), -c->max_vel, c->max_vel);
        }
        duty = vt / c->max_vel; /* feed-forward */
        if (has_enc) {
            float e = vt - p->vel;
            p->integ = rc_clampf(p->integ + c->vel_ki * e * dt, -1.0f, 1.0f); /* integrator anti-windup */
            duty += c->vel_kp * e + p->integ;
        }
    }
    apply_duty(c, p, duty);
}

static rc_err_t dc_read(rc_actuator_t *a, rc_joint_state_t *out)
{
    const rc_dc_motor_priv_t *p = (const rc_dc_motor_priv_t *)a->priv;
    out->position = p->pos;
    out->velocity = p->vel;
    out->effort = p->duty;
    return RC_OK;
}

const rc_actuator_ops_t rc_dc_motor_ops = {
    .modes = RC_MODE_BIT(RC_MODE_POSITION) | RC_MODE_BIT(RC_MODE_VELOCITY) |
             RC_MODE_BIT(RC_MODE_EFFORT),
    .init = dc_init,
    .enable = dc_enable,
    .write = dc_write,
    .update = dc_update,
    .read = dc_read,
};

const rc_actuator_ops_t rc_dc_motor_openloop_ops = {
    .modes = RC_MODE_BIT(RC_MODE_VELOCITY) | RC_MODE_BIT(RC_MODE_EFFORT),
    .init = dc_init_openloop,
    .enable = dc_enable,
    .write = dc_write,
    .update = dc_update,
    .read = NULL,
};
