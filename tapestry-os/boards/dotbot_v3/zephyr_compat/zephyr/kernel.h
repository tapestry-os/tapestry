/*
 * zephyr_compat/zephyr/kernel.h — NOT Zephyr. A DotBot v3 sandbox image has
 * no RTOS; this provides the few kernel calls tapestry-os/subsys/transport
 * (transport.c, gossip.c) make, so they compile unmodified. Implemented in
 * dotbot_platform.c / dotbot_compat.c on the SwarmIT bootloader and the RTC.
 */
#ifndef TAPESTRY_DOTBOT_COMPAT_KERNEL_H
#define TAPESTRY_DOTBOT_COMPAT_KERNEL_H

#include <stddef.h>
#include <stdint.h>

/* Milliseconds since dotbot_platform_init(). */
uint32_t k_uptime_get_32(void);
static inline int64_t k_uptime_get(void) { return (int64_t)k_uptime_get_32(); }
/* Free-running cycle counter (here: 32768 Hz RTC ticks), for jitter and seeds. */
uint32_t k_cycle_get_32(void);
/* Sleep; keeps feeding the SwarmIT watchdog meanwhile (thread context). */
int32_t  k_msleep(int32_t ms);

/* Zephyr's printk: diagnostics only, dropped unless a log sink is enabled. */
void printk(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif
#ifndef ARG_UNUSED
#define ARG_UNUSED(x) (void)(x)
#endif

/* IS_ENABLED(CONFIG_X): 1 when CONFIG_X is defined as 1, else 0 — Zephyr's
 * semantics, by the usual token-pasting trick. */
#define Z_COMPAT_ARG_PLACEHOLDER_1 0,
#define Z_COMPAT_TAKE_SECOND(ignored, val, ...) val
#define Z_COMPAT_IS_ENABLED3(arg) Z_COMPAT_TAKE_SECOND(arg 1, 0, 0)
#define Z_COMPAT_IS_ENABLED2(val) Z_COMPAT_IS_ENABLED3(Z_COMPAT_ARG_PLACEHOLDER_##val)
#define IS_ENABLED(config) Z_COMPAT_IS_ENABLED2(config)

#endif /* TAPESTRY_DOTBOT_COMPAT_KERNEL_H */
