/**
 * @file rc_port_freertos.h
 * @brief FreeRTOS port: call rc_osal_freertos_init() BEFORE rc_core_init(), or use
 *        rc_freertos_start() to create the control task + communication task for you.
 */
#ifndef RC_PORT_FREERTOS_H
#define RC_PORT_FREERTOS_H

#include "FreeRTOS.h"

#include "rc/rc_core.h"

#ifndef RC_FREERTOS_CTRL_STACK_WORDS
#define RC_FREERTOS_CTRL_STACK_WORDS 512 /* 2 KB: enough for IK + drivers */
#endif
#ifndef RC_FREERTOS_COMM_STACK_WORDS
#define RC_FREERTOS_COMM_STACK_WORDS 512
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** Create the OSAL mutex. Safe to call more than once. */
rc_err_t rc_osal_freertos_init(void);

/** Create the control task (high priority) and the communication task (lower priority). */
rc_err_t rc_freertos_start(rc_robot_t *robot, UBaseType_t control_prio, UBaseType_t comm_prio);

#ifdef __cplusplus
}
#endif

#endif /* RC_PORT_FREERTOS_H */
