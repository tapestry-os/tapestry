/*
 * tapestry_dotbot_config.h — the CONFIG_* values a Zephyr build would get
 * from Kconfig, for the Tapestry sources compiled into a DotBot v3 sandbox
 * image. Force-included into every Tapestry translation unit by
 * dotbot_v3.cmake (dotbot_v3_add_tapestry()).
 *
 * Unset options keep the sources' own defaults (csm.h fact tuning, etc.).
 */
#ifndef TAPESTRY_DOTBOT_CONFIG_H
#define TAPESTRY_DOTBOT_CONFIG_H

#define CONFIG_TAPESTRY_TRANSCEIVER_MARI   1     /* transceiver_mari.c */
#define CONFIG_HWINFO                      1     /* auto-ID nonce from the device id */
#define CONFIG_TAPESTRY_AUTO_ID_WINDOW_MS  4000  /* Kconfig default */

#endif /* TAPESTRY_DOTBOT_CONFIG_H */
