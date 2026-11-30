/**
 * @file rc_port_posix.h
 * @brief Port that runs on a PC (Linux/macOS): used for testing and simulation without hardware.
 */
#ifndef RC_PORT_POSIX_H
#define RC_PORT_POSIX_H

#include "rc/rc_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- OSAL --------------------------------------------------------- */
/** Enable the fake clock (deterministic tests). When enabled, time only advances via rc_posix_advance_us(). */
void rc_posix_use_fake_clock(bool on);
void rc_posix_advance_us(uint64_t us);

/* ---- Simulated HAL ------------------------------------------------- */
#define SIM_MAX_CH 64

extern const rc_hal_t rc_sim_hal;

extern uint32_t sim_pwm_us[SIM_MAX_CH];
extern float sim_pwm_duty[SIM_MAX_CH];
extern bool sim_gpio[SIM_MAX_CH];     /* logic level of each pin (input and output) */
extern int32_t sim_encoder[SIM_MAX_CH];
extern float sim_adc[SIM_MAX_CH];

void sim_reset(void);
/** Push bytes in as if the host had sent them to the MCU. */
void sim_rx_push(const uint8_t *data, size_t len);
/** Take the bytes the MCU has sent out (data to the host). */
size_t sim_tx_take(uint8_t *out, size_t max);

/**
 * Simple DC motor simulation: encoder enc_ch increases with the duty of pwm_ch,
 * direction from dir_pin, maximum speed counts_per_s. Call sim_step(dt) to run it.
 */
void sim_motor_link(uint8_t enc_ch, uint8_t pwm_ch, uint8_t dir_pin, float counts_per_s);
void sim_step(float dt);

#ifdef __cplusplus
}
#endif

#endif /* RC_PORT_POSIX_H */
