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
/* Every robot in one collective needs the same window: the Cutebots' (their
 * prj.conf). With a shorter one a DotBot claimed its id and fell silent
 * while the Cutebots were still negotiating; they took its unheard nonce
 * for a claimant's and gave its id away (mixed-fleet run, 2026-11-16). */
#define CONFIG_TAPESTRY_AUTO_ID_WINDOW_MS  8000

#endif /* TAPESTRY_DOTBOT_CONFIG_H */
