/**
 * @file rc_osal.h
 * @brief OS Abstraction Layer: what robot_core needs from the operating system.
 *
 * Each port (ports/posix, ports/freertos, ports/cortexm_baremetal, or
 * your own RTOS kernel) only needs to implement the 5 functions below.
 * The core never calls FreeRTOS/Zephyr APIs directly.
 */
#ifndef RC_OSAL_H
#define RC_OSAL_H

#include "rc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Monotonic time in microseconds since boot. */
uint64_t rc_osal_time_us(void);

/** Sleep (yield the CPU) for about ms milliseconds. Bare-metal may busy-wait. */
void rc_osal_sleep_ms(uint32_t ms);

/**
 * Sleep until *next_wake_us, then add period_us to that deadline.
 * Used for fixed-period control loops without time drift.
 */
void rc_osal_sleep_until(uint64_t *next_wake_us, uint32_t period_us);

/**
 * Lock protecting robot state between the communication task and the control task.
 * Recursive locking is not required: the core never locks twice.
 */
void rc_osal_lock(void);
void rc_osal_unlock(void);

#ifdef __cplusplus
}
#endif

#endif /* RC_OSAL_H */
