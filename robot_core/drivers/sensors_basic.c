/**
 * @file sensors_basic.c
 * @brief Basic sensors: analog ADC and digital GPIO.
 */
#include "rc/rc_drivers.h"
#include "rc/rc_hal.h"

/* ---- ADC --------------------------------------------------------- */
static rc_err_t adc_init(rc_sensor_t *s)
{
    const rc_hal_t *h = rc_hal();
    if (!s->cfg) {
        return RC_ERR_PARAM;
    }
    return (h && h->adc_read) ? RC_OK : RC_ERR_HW;
}

static uint8_t adc_read(rc_sensor_t *s, float *out, uint8_t max)
{
    const rc_sensor_adc_cfg_t *c = (const rc_sensor_adc_cfg_t *)s->cfg;
    if (max < 1) {
        return 0;
    }
    out[0] = rc_hal()->adc_read(c->ch) * c->scale + c->offset;
    return 1;
}

const rc_sensor_ops_t rc_sensor_adc_ops = {
    .init = adc_init,
    .read = adc_read,
};

/* ---- GPIO -------------------------------------------------------- */
static rc_err_t gpio_init(rc_sensor_t *s)
{
    const rc_sensor_gpio_cfg_t *c = (const rc_sensor_gpio_cfg_t *)s->cfg;
    const rc_hal_t *h = rc_hal();
    if (!c || (c->count && !c->pins)) {
        return RC_ERR_PARAM;
    }
    return (h && h->gpio_read) ? RC_OK : RC_ERR_HW;
}

static uint8_t gpio_read(rc_sensor_t *s, float *out, uint8_t max)
{
    const rc_sensor_gpio_cfg_t *c = (const rc_sensor_gpio_cfg_t *)s->cfg;
    uint8_t n = (c->count < max) ? c->count : max;
    for (uint8_t i = 0; i < n; i++) {
        bool level = rc_hal()->gpio_read(c->pins[i]);
        bool active = c->active_low ? !level : level;
        out[i] = active ? 1.0f : 0.0f;
    }
    return n;
}

const rc_sensor_ops_t rc_sensor_gpio_ops = {
    .init = gpio_init,
    .read = gpio_read,
};
