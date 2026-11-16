/*
 * dotbot_platform.h — time, sleep and the background task for a DotBot v3
 * sandbox image (no RTOS).
 *
 * One RTC channel ticks every DOTBOT_PLATFORM_TICK_MS. Time is the RTC
 * counter extended past its 24-bit wrap. While anything sleeps
 * (k_msleep(), including auto-ID's multi-second waits), the sleeper runs
 * the registered background task once per elapsed tick, in thread context
 * — where SwarmIT's position and keep-alive calls must be made — so the
 * wheel control loop keeps running and the watchdog stays fed even while
 * Tapestry blocks.
 */

#ifndef TAPESTRY_DOTBOT_PLATFORM_H
#define TAPESTRY_DOTBOT_PLATFORM_H

#include <stdint.h>

#define DOTBOT_PLATFORM_TICK_MS 10u
#define DOTBOT_PLATFORM_RTC     0     /* DotBot-libs timer device */

/* Background task: `elapsed` platform ticks since its previous run (>1 when
 * the caller was busy). Must return well within one tick. */
typedef void (*dotbot_background_fn_t)(uint32_t elapsed);

void dotbot_platform_init(void);
void dotbot_platform_set_background(dotbot_background_fn_t fn);

/* Run the background task for any ticks that have elapsed, without sleeping.
 * k_msleep() calls this; so can a busy loop. */
void dotbot_platform_service(void);

#endif /* TAPESTRY_DOTBOT_PLATFORM_H */
