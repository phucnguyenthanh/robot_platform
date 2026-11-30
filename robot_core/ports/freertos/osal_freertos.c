/**
 * @file osal_freertos.c
 * @brief OSAL for FreeRTOS (CMSIS-RTOS in STM32CubeIDE works too).
 *
 * Requires in FreeRTOSConfig.h: configUSE_MUTEXES = 1.
 * Time resolution = 1 tick (usually 1 ms). The control period should be a multiple
 * of the tick: with a 1 kHz tick, control_hz of 50/100/200/250/500/1000 all work.
 * Need more precise µs: define RC_FREERTOS_TIME_US_HOOK and write your own
 * uint64_t rc_port_time_us_hw(void) (e.g. read a 32-bit timer running at 1 MHz).
 */
#include "rc_port_freertos.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include "rc/rc_osal.h"

static SemaphoreHandle_t s_mutex;

#define US_PER_TICK (1000000u / (uint32_t)configTICK_RATE_HZ)

rc_err_t rc_osal_freertos_init(void)
{
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex(); /* FreeRTOS mutexes have priority inheritance */
    }
    return s_mutex ? RC_OK : RC_ERR_NOMEM;
}

#ifdef RC_FREERTOS_TIME_US_HOOK
uint64_t rc_port_time_us_hw(void);
uint64_t rc_osal_time_us(void)
{
    return rc_port_time_us_hw();
}
#else
uint64_t rc_osal_time_us(void)
{
    /* Extend the 32-bit tick to 64 bits so it does not overflow after ~49 days */
    static TickType_t s_last;
    static uint64_t s_high;
    taskENTER_CRITICAL();
    TickType_t now = xTaskGetTickCount();
    if (now < s_last) {
        s_high += (uint64_t)1 << (sizeof(TickType_t) * 8u);
    }
    s_last = now;
    uint64_t ticks = s_high + (uint64_t)now;
    taskEXIT_CRITICAL();
    return ticks * US_PER_TICK;
}
#endif

void rc_osal_sleep_ms(uint32_t ms)
{
    TickType_t t = pdMS_TO_TICKS(ms);
    vTaskDelay(t ? t : 1);
}

void rc_osal_sleep_until(uint64_t *next_wake_us, uint32_t period_us)
{
    TickType_t prev = (TickType_t)(*next_wake_us / US_PER_TICK);
    TickType_t inc = (TickType_t)(period_us / US_PER_TICK);
    if (inc == 0) {
        inc = 1;
    }
    vTaskDelayUntil(&prev, inc);
    *next_wake_us += period_us;
}

void rc_osal_lock(void)
{
    (void)xSemaphoreTake(s_mutex, portMAX_DELAY);
}

void rc_osal_unlock(void)
{
    (void)xSemaphoreGive(s_mutex);
}

/* ------------------------------------------------------------------ */
/* Helper that creates the 2 tasks                                     */
/* ------------------------------------------------------------------ */
static void control_task(void *arg)
{
    rc_core_control_loop((rc_robot_t *)arg);
}

static void comm_task(void *arg)
{
    rc_core_comm_loop((rc_robot_t *)arg);
}

rc_err_t rc_freertos_start(rc_robot_t *robot, UBaseType_t control_prio, UBaseType_t comm_prio)
{
    if (rc_osal_freertos_init() != RC_OK) {
        return RC_ERR_NOMEM;
    }
    if (xTaskCreate(control_task, "rc_ctrl", RC_FREERTOS_CTRL_STACK_WORDS, robot, control_prio,
                    NULL) != pdPASS) {
        return RC_ERR_NOMEM;
    }
    if (xTaskCreate(comm_task, "rc_comm", RC_FREERTOS_COMM_STACK_WORDS, robot, comm_prio, NULL) !=
        pdPASS) {
        return RC_ERR_NOMEM;
    }
    return RC_OK;
}
