/**
 * @file osal_posix.c
 * @brief POSIX OSAL (pthread + clock_gettime), with a fake-clock mode for testing.
 */
#define _POSIX_C_SOURCE 200809L
#include <pthread.h>
#include <time.h>

#include "rc/rc_osal.h"
#include "rc_port_posix.h"

static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static bool s_fake;
static uint64_t s_fake_us;

void rc_posix_use_fake_clock(bool on)
{
    s_fake = on;
    s_fake_us = 1000000u; /* start at 1 s so logs are easier to read */
}

void rc_posix_advance_us(uint64_t us)
{
    s_fake_us += us;
}

uint64_t rc_osal_time_us(void)
{
    if (s_fake) {
        return s_fake_us;
    }
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

void rc_osal_sleep_ms(uint32_t ms)
{
    if (s_fake) {
        s_fake_us += (uint64_t)ms * 1000u;
        return;
    }
    struct timespec ts = {(time_t)(ms / 1000u), (long)(ms % 1000u) * 1000000L};
    nanosleep(&ts, NULL);
}

void rc_osal_sleep_until(uint64_t *next_wake_us, uint32_t period_us)
{
    *next_wake_us += period_us;
    uint64_t now = rc_osal_time_us();
    if (*next_wake_us <= now) {
        return; /* deadline already passed: run immediately */
    }
    uint64_t wait = *next_wake_us - now;
    if (s_fake) {
        s_fake_us += wait;
        return;
    }
    struct timespec ts = {(time_t)(wait / 1000000u), (long)(wait % 1000000u) * 1000L};
    nanosleep(&ts, NULL);
}

void rc_osal_lock(void)
{
    pthread_mutex_lock(&s_lock);
}

void rc_osal_unlock(void)
{
    pthread_mutex_unlock(&s_lock);
}
