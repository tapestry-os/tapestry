/*
 * zephyr_compat/zephyr/logging/log.h — NOT Zephyr; see ../kernel.h.
 *
 * Log lines at or above DOTBOT_LOG_LEVEL go to dotbot_log() (dotbot_platform.c),
 * which sends them through SwarmIT's log channel: `dotbot swarm monitor`
 * shows them. Each line costs radio airtime, so the default keeps warnings
 * and errors only.
 */
#ifndef TAPESTRY_DOTBOT_COMPAT_LOG_H
#define TAPESTRY_DOTBOT_COMPAT_LOG_H

#define LOG_LEVEL_NONE 0
#define LOG_LEVEL_ERR  1
#define LOG_LEVEL_WRN  2
#define LOG_LEVEL_INF  3
#define LOG_LEVEL_DBG  4

#ifndef DOTBOT_LOG_LEVEL
#define DOTBOT_LOG_LEVEL LOG_LEVEL_WRN
#endif

void dotbot_log(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

#define LOG_MODULE_REGISTER(name, ...) \
    static const char *const z_compat_log_module_##name __attribute__((unused)) = #name
#define LOG_MODULE_DECLARE(name, ...) \
    LOG_MODULE_REGISTER(name)

#define Z_COMPAT_LOG(lvl, ...)                                   \
    do {                                                         \
        if ((lvl) <= DOTBOT_LOG_LEVEL) {                         \
            dotbot_log((lvl), __VA_ARGS__);                      \
        }                                                        \
    } while (0)

#define LOG_ERR(...) Z_COMPAT_LOG(LOG_LEVEL_ERR, __VA_ARGS__)
#define LOG_WRN(...) Z_COMPAT_LOG(LOG_LEVEL_WRN, __VA_ARGS__)
#define LOG_INF(...) Z_COMPAT_LOG(LOG_LEVEL_INF, __VA_ARGS__)
#define LOG_DBG(...) Z_COMPAT_LOG(LOG_LEVEL_DBG, __VA_ARGS__)

#endif /* TAPESTRY_DOTBOT_COMPAT_LOG_H */
