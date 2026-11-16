/*
 * dotbot_platform.c — see dotbot_platform.h. Also the zephyr_compat/ clock
 * and sleep (k_uptime_get_32, k_cycle_get_32, k_msleep); logging, RNG and the
 * device id are in dotbot_compat.c, which must not see DotBot-libs' timer.h
 * (its timer_t collides with the C library's <sys/types.h>).
 */

#include "dotbot_platform.h"

#include <nrf.h>
#include <stdbool.h>
#include <string.h>

#include "swarmit.h"
#include "timer.h"          /* DotBot-libs RTC driver */

#include <zephyr/kernel.h>

#define RTC_HZ          32768u
#define RTC_MASK        0x00FFFFFFu
/* Without a background task, still feed the watchdog this often. */
#define KEEPALIVE_MS    100u

static volatile uint32_t s_ticks;          /* written by the RTC callback only */
static uint32_t          s_served;         /* ticks the background has seen */
static dotbot_background_fn_t s_background;
static uint32_t          s_last_keepalive_ms;

static void on_tick(void)
{
    s_ticks++;
}

void dotbot_platform_init(void)
{
    db_timer_init(DOTBOT_PLATFORM_RTC);
    db_timer_set_periodic_ms(DOTBOT_PLATFORM_RTC, 0, DOTBOT_PLATFORM_TICK_MS, &on_tick);
    swarmit_init_rng();
}

void dotbot_platform_set_background(dotbot_background_fn_t fn)
{
    s_served     = s_ticks;
    s_background = fn;
}

/* ── time ────────────────────────────────────────────────────────────────── */

/* RTC ticks since init, extended past the 24-bit counter. Called at least
 * every few seconds (every sleep and loop does), far inside the 512 s wrap. */
static uint64_t rtc_ticks64(void)
{
    static uint32_t last;
    static uint64_t high;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = db_timer_ticks(DOTBOT_PLATFORM_RTC) & RTC_MASK;
    if (now < last) {
        high += (uint64_t)RTC_MASK + 1u;
    }
    last = now;
    uint64_t t = high + now;
    __set_PRIMASK(primask);
    return t;
}

uint32_t k_uptime_get_32(void)
{
    return (uint32_t)((rtc_ticks64() * 1000u) / RTC_HZ);
}

uint32_t k_cycle_get_32(void)
{
    return (uint32_t)rtc_ticks64();
}

void dotbot_platform_service(void)
{
    uint32_t now     = s_ticks;
    uint32_t elapsed = now - s_served;
    if (elapsed != 0u) {
        s_served = now;
        if (s_background != NULL) {
            s_background(elapsed);
        }
    }
    if (s_background == NULL) {
        uint32_t ms = k_uptime_get_32();
        if (ms - s_last_keepalive_ms >= KEEPALIVE_MS) {
            s_last_keepalive_ms = ms;
            swarmit_keep_alive();
        }
    }
}

int32_t k_msleep(int32_t ms)
{
    uint32_t start = k_uptime_get_32();
    while ((int32_t)(k_uptime_get_32() - start) < ms) {
        dotbot_platform_service();
        __WFE();                 /* the RTC tick wakes us every 10 ms */
    }
    dotbot_platform_service();
    return 0;
}
