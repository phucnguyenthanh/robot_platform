/**
 * @file servo_pwm.c
 * @brief RC servo driven by pulse width (open loop, POSITION mode only).
 */
#include "rc/rc_drivers.h"
#include "rc/rc_hal.h"

static rc_err_t servo_init(rc_actuator_t *a)
{
    const rc_servo_pwm_cfg_t *c = (const rc_servo_pwm_cfg_t *)a->cfg;
    rc_servo_pwm_priv_t *p = (rc_servo_pwm_priv_t *)a->priv;
    const rc_hal_t *h = rc_hal();
    if (!c || !p) {
        return RC_ERR_PARAM;
    }
    if (!h || !h->pwm_set_pulse_us) {
        return RC_ERR_HW;
    }
    if (!(c->max_angle > c->min_angle) || c->max_us <= c->min_us) {
        return RC_ERR_PARAM;
    }
    p->last = 0.0f;
    p->enabled = false;
    return h->pwm_set_pulse_us(c->pwm_ch, 0);
}

static rc_err_t servo_enable(rc_actuator_t *a, bool on)
{
    const rc_servo_pwm_cfg_t *c = (const rc_servo_pwm_cfg_t *)a->cfg;
    rc_servo_pwm_priv_t *p = (rc_servo_pwm_priv_t *)a->priv;
    p->enabled = on;
    if (!on) {
        return rc_hal()->pwm_set_pulse_us(c->pwm_ch, 0); /* stop pulses: servo goes limp */
    }
    return RC_OK; /* the first pulse is emitted on the next write() */
}

static rc_err_t servo_write(rc_actuator_t *a, rc_cmd_mode_t mode, float value)
{
    const rc_servo_pwm_cfg_t *c = (const rc_servo_pwm_cfg_t *)a->cfg;
    rc_servo_pwm_priv_t *p = (rc_servo_pwm_priv_t *)a->priv;
    if (mode != RC_MODE_POSITION) {
        return RC_ERR_UNSUPPORTED;
    }
    float v = rc_clampf(value, c->min_angle, c->max_angle);
    p->last = v;
    if (!p->enabled) {
        return RC_OK;
    }
    float ratio = (v - c->min_angle) / (c->max_angle - c->min_angle);
    float us = (float)c->min_us + ratio * (float)(c->max_us - c->min_us);
    return rc_hal()->pwm_set_pulse_us(c->pwm_ch, (uint32_t)(us + 0.5f));
}

const rc_actuator_ops_t rc_servo_pwm_ops = {
    .modes = RC_MODE_BIT(RC_MODE_POSITION),
    .init = servo_init,
    .enable = servo_enable,
    .write = servo_write,
    .update = NULL,
    .read = NULL, /* open loop: real position unknown */
};
