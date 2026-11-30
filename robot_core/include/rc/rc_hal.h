/**
 * @file rc_hal.h
 * @brief Hardware Abstraction Layer: what the drivers need from the board.
 *
 * Each board (Nucleo F446RE, ESP32, custom board...) fills in an rc_hal_t table
 * and calls rc_hal_register() before rc_core_init(). Functions the board lacks
 * are left NULL; a driver that needs one will report RC_ERR_HW at init.
 *
 * "Channel" (ch) and "pin" numbers are logical numbers the board maps to
 * real timers/GPIOs, or to external chips such as the PCA9685 (16 servo channels over I2C).
 */
#ifndef RC_HAL_H
#define RC_HAL_H

#include "rc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /** Set the pulse width (µs) of a servo-style PWM channel (~20 ms period). 0 = pulses off. */
    rc_err_t (*pwm_set_pulse_us)(uint8_t ch, uint32_t pulse_us);
    /** Set duty 0..1 on a high-frequency PWM channel (DC motor driver). */
    rc_err_t (*pwm_set_duty)(uint8_t ch, float duty);
    /** Write/read a digital GPIO. */
    rc_err_t (*gpio_write)(uint8_t pin, bool level);
    bool (*gpio_read)(uint8_t pin);
    /** Read the accumulated encoder counter (signed; wrapping past 32 bits is acceptable). */
    int32_t (*encoder_read)(uint8_t ch);
    /** Read the ADC normalised to 0..1. */
    float (*adc_read)(uint8_t ch);
    /** Send bytes to the host. Should use a buffer/DMA to avoid blocking for long. Returns the number of bytes accepted. */
    size_t (*comm_write)(const uint8_t *data, size_t len);
    /** Read up to max bytes received from the host. NON-blocking: returns 0 if nothing is available. */
    size_t (*comm_read)(uint8_t *buf, size_t max);
} rc_hal_t;

/** Register the board's HAL table. Call once at startup. */
void rc_hal_register(const rc_hal_t *hal);

/** Get the current HAL table (NULL if none registered). */
const rc_hal_t *rc_hal(void);

#ifdef __cplusplus
}
#endif

#endif /* RC_HAL_H */
