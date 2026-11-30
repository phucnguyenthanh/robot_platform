/**
 * @file rc_core.h
 * @brief Main robot_core API.
 *
 * Two ways to run it:
 *
 * 1) Bare-metal (no RTOS):
 *        rc_hal_register(&board_hal);
 *        rc_core_init(&robot, &my_robot_desc);
 *        for (;;) rc_core_spin_once(&robot);
 *
 * 2) With an RTOS (FreeRTOS, Zephyr, your own kernel...): create 2 tasks
 *        HIGH priority task: rc_core_control_loop(&robot);  // fixed period
 *        LOW priority task : rc_core_comm_loop(&robot);     // receives commands from the host
 */
#ifndef RC_CORE_H
#define RC_CORE_H

#include "rc_robot.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Validate the configuration, initialise actuators/sensors/profile. Robot starts DISABLED. */
rc_err_t rc_core_init(rc_robot_t *r, const rc_robot_desc_t *desc);

/** Read data from the HAL, split frames, handle commands. Non-blocking. */
void rc_core_poll_comm(rc_robot_t *r);

/** One control cycle. dt is in seconds. Call at exactly control_hz. */
void rc_core_control_tick(rc_robot_t *r, float dt);

/** Bare-metal: call continuously from the main loop. Keeps the control_hz rate by itself. */
void rc_core_spin_once(rc_robot_t *r);

/** Infinite loop for the control task (uses rc_osal_sleep_until). */
void rc_core_control_loop(rc_robot_t *r);

/** Infinite loop for the communication task. */
void rc_core_comm_loop(rc_robot_t *r);

/** Turn power to the whole robot on/off. Cannot enable while in FAULT. */
rc_err_t rc_core_enable(rc_robot_t *r, bool on);

/** Emergency stop: cut power, enter FAULT with the given fault flag. */
void rc_core_estop(rc_robot_t *r, uint16_t fault);

/** Clear faults, return to DISABLED. Fails if the physical E-stop is still pressed. */
rc_err_t rc_core_clear_faults(rc_robot_t *r);

/** Handle one decoded payload (normally called by poll_comm; public for testing). */
void rc_core_handle_payload(rc_robot_t *r, const uint8_t *payload, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* RC_CORE_H */
