/**
 * @file rc_hal.c
 * @brief Registration of the board's HAL table.
 */
#include "rc/rc_hal.h"

static const rc_hal_t *g_hal;

void rc_hal_register(const rc_hal_t *hal)
{
    g_hal = hal;
}

const rc_hal_t *rc_hal(void)
{
    return g_hal;
}
