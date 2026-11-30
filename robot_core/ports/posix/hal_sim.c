/**
 * @file hal_sim.c
 * @brief Simulated HAL: records every PWM/GPIO command, in-RAM communication buffers.
 */
#include <string.h>

#include "rc_port_posix.h"

uint32_t sim_pwm_us[SIM_MAX_CH];
float sim_pwm_duty[SIM_MAX_CH];
bool sim_gpio[SIM_MAX_CH];
int32_t sim_encoder[SIM_MAX_CH];
float sim_adc[SIM_MAX_CH];

#define SIM_BUF 8192
static uint8_t s_rx[SIM_BUF];
static size_t s_rx_head, s_rx_tail;
static uint8_t s_tx[SIM_BUF];
static size_t s_tx_len;

typedef struct {
    uint8_t enc, pwm, dir;
    float cps;
    float frac;
} sim_motor_t;
static sim_motor_t s_motor[8];
static size_t s_nmotor;

void sim_reset(void)
{
    memset(sim_pwm_us, 0, sizeof sim_pwm_us);
    memset(sim_pwm_duty, 0, sizeof sim_pwm_duty);
    memset(sim_gpio, 0, sizeof sim_gpio);
    memset(sim_encoder, 0, sizeof sim_encoder);
    memset(sim_adc, 0, sizeof sim_adc);
    s_rx_head = s_rx_tail = 0;
    s_tx_len = 0;
    s_nmotor = 0;
}

void sim_rx_push(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        size_t next = (s_rx_head + 1) % SIM_BUF;
        if (next == s_rx_tail) {
            return; /* full: drop, like an overflowing UART */
        }
        s_rx[s_rx_head] = data[i];
        s_rx_head = next;
    }
}

size_t sim_tx_take(uint8_t *out, size_t max)
{
    size_t n = (s_tx_len < max) ? s_tx_len : max;
    memcpy(out, s_tx, n);
    memmove(s_tx, s_tx + n, s_tx_len - n);
    s_tx_len -= n;
    return n;
}

void sim_motor_link(uint8_t enc_ch, uint8_t pwm_ch, uint8_t dir_pin, float counts_per_s)
{
    if (s_nmotor < RC_ARRAY_LEN(s_motor)) {
        s_motor[s_nmotor++] = (sim_motor_t){enc_ch, pwm_ch, dir_pin, counts_per_s, 0.0f};
    }
}

void sim_step(float dt)
{
    for (size_t i = 0; i < s_nmotor; i++) {
        sim_motor_t *m = &s_motor[i];
        float sign = sim_gpio[m->dir] ? 1.0f : -1.0f;
        float counts = sign * sim_pwm_duty[m->pwm] * m->cps * dt + m->frac;
        int32_t whole = (int32_t)counts;
        m->frac = counts - (float)whole;
        sim_encoder[m->enc] += whole;
    }
}

/* ---- HAL functions ------------------------------------------------- */
static rc_err_t pwm_us(uint8_t ch, uint32_t us)
{
    if (ch >= SIM_MAX_CH) {
        return RC_ERR_PARAM;
    }
    sim_pwm_us[ch] = us;
    return RC_OK;
}

static rc_err_t pwm_duty(uint8_t ch, float duty)
{
    if (ch >= SIM_MAX_CH) {
        return RC_ERR_PARAM;
    }
    sim_pwm_duty[ch] = duty;
    return RC_OK;
}

static rc_err_t gpio_w(uint8_t pin, bool level)
{
    if (pin >= SIM_MAX_CH) {
        return RC_ERR_PARAM;
    }
    sim_gpio[pin] = level;
    return RC_OK;
}

static bool gpio_r(uint8_t pin)
{
    return (pin < SIM_MAX_CH) ? sim_gpio[pin] : false;
}

static int32_t enc_r(uint8_t ch)
{
    return (ch < SIM_MAX_CH) ? sim_encoder[ch] : 0;
}

static float adc_r(uint8_t ch)
{
    return (ch < SIM_MAX_CH) ? sim_adc[ch] : 0.0f;
}

static size_t comm_w(const uint8_t *data, size_t len)
{
    if (s_tx_len + len > SIM_BUF) {
        return 0;
    }
    memcpy(s_tx + s_tx_len, data, len);
    s_tx_len += len;
    return len;
}

static size_t comm_r(uint8_t *buf, size_t max)
{
    size_t n = 0;
    while (n < max && s_rx_tail != s_rx_head) {
        buf[n++] = s_rx[s_rx_tail];
        s_rx_tail = (s_rx_tail + 1) % SIM_BUF;
    }
    return n;
}

const rc_hal_t rc_sim_hal = {
    .pwm_set_pulse_us = pwm_us,
    .pwm_set_duty = pwm_duty,
    .gpio_write = gpio_w,
    .gpio_read = gpio_r,
    .encoder_read = enc_r,
    .adc_read = adc_r,
    .comm_write = comm_w,
    .comm_read = comm_r,
};
