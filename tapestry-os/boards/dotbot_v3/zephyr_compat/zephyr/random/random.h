/*
 * zephyr_compat/zephyr/random/random.h — NOT Zephyr; see ../kernel.h.
 * sys_rand32_get() from the nRF5340 hardware RNG, via SwarmIT.
 */
#ifndef TAPESTRY_DOTBOT_COMPAT_RANDOM_H
#define TAPESTRY_DOTBOT_COMPAT_RANDOM_H

#include <stdint.h>

uint32_t sys_rand32_get(void);

#endif /* TAPESTRY_DOTBOT_COMPAT_RANDOM_H */
