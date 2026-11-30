/**
 * @file rc_port_cortexm.h
 * @brief Port bare-metal Cortex-M3/M4/M7.
 */
#ifndef RC_PORT_CORTEXM_H
#define RC_PORT_CORTEXM_H

#ifdef __cplusplus
extern "C" {
#endif

/** Enable the DWT cycle counter. Call after SystemClock_Config(), before rc_core_init(). */
void rc_osal_cortexm_init(void);

#ifdef __cplusplus
}
#endif

#endif /* RC_PORT_CORTEXM_H */
