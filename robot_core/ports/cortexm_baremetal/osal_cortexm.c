/**
 * @file osal_cortexm.c
 * @brief Bare-metal OSAL for Cortex-M3/M4/M7 (no RTOS), timing via DWT CYCCNT.
 *
 * - Call rc_osal_cortexm_init() once after configuring the clock (SystemClock_Config).
 * - rc_osal_time_us() must be called at least once every 2^32 CPU cycles (~25 s at 168 MHz);
 *   rc_core_spin_once() is called continuously, so this always holds.
 * - Cortex-M0/M0+ have no DWT: use a 1 ms SysTick instead (modify rc_osal_time_us).
 *
 * The chip's CMSIS header is selected with RC_CMSIS_DEVICE_HEADER, STM32F4 by default.
 */
#ifndef RC_CMSIS_DEVICE_HEADER
#define RC_CMSIS_DEVICE_HEADER "stm32f4xx.h"
#endif
#include RC_CMSIS_DEVICE_HEADER

#include "rc/rc_osal.h"
#include "rc_port_cortexm.h"

static uint32_t s_last_cyc;
static uint64_t s_cycles;

void rc_osal_cortexm_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_last_cyc = 0;
    s_cycles = 0;
}

uint64_t rc_osal_time_us(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint32_t now = DWT->CYCCNT;
    s_cycles += (uint32_t)(now - s_last_cyc); /* unsigned subtraction: correct even on wrap-around */
    s_last_cyc = now;
    uint64_t cyc = s_cycles;
    __set_PRIMASK(pm);
    return cyc / (SystemCoreClock / 1000000u);
}

void rc_osal_sleep_ms(uint32_t ms)
{
    uint64_t end = rc_osal_time_us() + (uint64_t)ms * 1000u;
    while (rc_osal_time_us() < end) {
    }
}

void rc_osal_sleep_until(uint64_t *next_wake_us, uint32_t period_us)
{
    *next_wake_us += period_us;
    while (rc_osal_time_us() < *next_wake_us) {
    }
}

/*
 * Bare-metal: poll_comm and control_tick both run sequentially in the main loop,
 * and interrupts (UART, timer) never touch robot state. The lock is therefore a
 * no-op. Do NOT disable interrupts here: a control tick can take a few ms (I2C writes
 * to the PCA9685), and disabling interrupts that long would drop UART bytes and stall HAL_GetTick.
 * If you call rc_core_*() from an interrupt, you must add a suitable lock yourself.
 */
void rc_osal_lock(void)
{
}

void rc_osal_unlock(void)
{
}
