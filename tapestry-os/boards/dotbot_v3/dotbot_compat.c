/*
 * dotbot_compat.c — the zephyr_compat/ logging, RNG and device-id stand-ins
 * for a DotBot v3 sandbox image, on the SwarmIT bootloader calls. Kept apart
 * from dotbot_platform.c: it needs the C library's <stdio.h>/<sys/types.h>,
 * whose timer_t collides with DotBot-libs' timer.h.
 */

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/types.h>

#include "swarmit.h"

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>

/* ── logging ─────────────────────────────────────────────────────────────── */

#define LOG_LINE_MAX 127u        /* swarmit_log_data() limit */

void dotbot_log(int level, const char *fmt, ...)
{
    static const char tag[] = "?EWID";
    uint8_t line[LOG_LINE_MAX];
    int n = snprintf((char *)line, sizeof(line), "%c ",
                     tag[(level >= 0 && level <= 4) ? level : 0]);
    va_list ap;
    va_start(ap, fmt);
    int m = vsnprintf((char *)line + n, sizeof(line) - (size_t)n, fmt, ap);
    va_end(ap);
    size_t len = (size_t)n + (m < 0 ? 0u : (size_t)m);
    if (len > sizeof(line) - 1u) {
        len = sizeof(line) - 1u;
    }
    swarmit_log_data(line, len);
}

void printk(const char *fmt, ...)
{
    /* transport.c's per-cycle CSV metrics: far too frequent for the radio
     * log channel, so only at debug level. */
#if DOTBOT_LOG_LEVEL >= LOG_LEVEL_DBG
    char line[LOG_LINE_MAX];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    dotbot_log(LOG_LEVEL_DBG, "%s", line);
#else
    (void)fmt;
#endif
}

/* ── RNG and device id ───────────────────────────────────────────────────── */

uint32_t sys_rand32_get(void)
{
    uint32_t r = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t b = 0;
        swarmit_read_rng(&b);
        r = (r << 8) | b;
    }
    return r;
}

ssize_t hwinfo_get_device_id(uint8_t *buffer, size_t length)
{
    uint64_t id = swarmit_read_device_id();
    size_t n = length < sizeof(id) ? length : sizeof(id);
    for (size_t i = 0; i < n; i++) {   /* big-endian, as Zephyr's nRF driver */
        buffer[i] = (uint8_t)(id >> (8u * (sizeof(id) - 1u - i)));
    }
    return (ssize_t)n;
}

/* ── heap ────────────────────────────────────────────────────────────────── */

/* The C library's sbrk, bounded: newlib-nano's float formatting can
 * allocate, and nosys.specs' _sbrk would grow the heap into the stack
 * unchecked. The linker script reserves [__heap_start__, __heap_end__). */
#include <errno.h>
extern uint8_t __heap_start__[];
extern uint8_t __heap_end__[];

void *_sbrk(ptrdiff_t increment)
{
    static uint8_t *brk = __heap_start__;
    if (increment > __heap_end__ - brk || increment < __heap_start__ - brk) {
        errno = ENOMEM;
        return (void *)-1;
    }
    uint8_t *prev = brk;
    brk += increment;
    return prev;
}
