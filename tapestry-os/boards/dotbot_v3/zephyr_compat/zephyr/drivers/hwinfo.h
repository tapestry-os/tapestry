/*
 * zephyr_compat/zephyr/drivers/hwinfo.h — NOT Zephyr; see ../kernel.h.
 * The chip's 64-bit device id (the DotBot's address), via SwarmIT; auto-ID
 * derives its nonce from it.
 */
#ifndef TAPESTRY_DOTBOT_COMPAT_HWINFO_H
#define TAPESTRY_DOTBOT_COMPAT_HWINFO_H

#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

ssize_t hwinfo_get_device_id(uint8_t *buffer, size_t length);

#endif /* TAPESTRY_DOTBOT_COMPAT_HWINFO_H */
