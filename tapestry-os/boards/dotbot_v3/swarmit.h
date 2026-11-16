/*
 * swarmit.h — the SwarmIT 0.12.0 bootloader calls a DotBot v3 sandbox image
 * can make (the non-secure-callable veneers at swarmit_nsc_0.12.0.ld).
 *
 * Prototypes follow swarmit 0.12.0's device/bootloader/Source/cmse_implib.h.
 * Its rules apply:
 *   - every pointer must point into non-secure memory, and an out-pointer
 *     must be aligned for its type, or the call silently does nothing;
 *   - the position, log and keep-alive calls take a shared-memory mutex:
 *     call them from thread context, never from an interrupt handler;
 *   - swarmit_keep_alive() feeds the application watchdog (WDT0, 1 s) and
 *     runs the LH2 solve: call it at least every few hundred ms.
 */

#ifndef TAPESTRY_DOTBOT_V3_SWARMIT_H
#define TAPESTRY_DOTBOT_V3_SWARMIT_H

#include <stddef.h>
#include <stdint.h>

#include "lh2_geometry.h"   /* DotBot-libs drv/: db_lh2_floor_line_t */

/* LH2 position in the calibrated site frame, mm. Pass a 4-byte-aligned one. */
typedef struct __attribute__((packed, aligned(4))) {
    uint32_t x;
    uint32_t y;
} swarmit_position_t;

/* Called from swarmit_ipc_isr() with one received Mari payload. */
typedef void (*swarmit_rx_cb_t)(const uint8_t *data, size_t length);

void     swarmit_keep_alive(void);

/* Radio: raw_data is sent as-is (its first byte is the payload type the
 * gateway and controller see); data_packet prefixes PACKET_DATA + length. */
void     swarmit_send_raw_data(const uint8_t *packet, uint8_t length);
void     swarmit_send_data_packet(const uint8_t *packet, uint8_t length);
/* Call from IPC_IRQHandler: hands each received payload to `cb`. */
void     swarmit_ipc_isr(swarmit_rx_cb_t cb);
/* Slotframe of the joined Mari schedule, us; 0 while not joined. */
uint32_t swarmit_get_min_tx_interval_us(void);

void     swarmit_init_rng(void);
void     swarmit_read_rng(uint8_t *value);
uint64_t swarmit_read_device_id(void);
/* At most 127 bytes; shows up in `dotbot swarm monitor`. */
void     swarmit_log_data(uint8_t *data, size_t length);
/* Supercap voltage, mV. */
void     swarmit_get_battery_level(uint16_t *battery_mv);

/* LH2 */
void     swarmit_localization_get_position(swarmit_position_t *position);
/* Position plus the solve's sequence number (advances once per new solve). */
uint32_t swarmit_localization_get_fix(swarmit_position_t *position);
uint8_t  swarmit_localization_get_lines(db_lh2_floor_line_t *lines, uint8_t max);
/* Call from SPIM4_IRQHandler. */
void     swarmit_localization_handle_isr(void);

void     swarmit_saadc_read(uint8_t channel, uint16_t *value);

#endif /* TAPESTRY_DOTBOT_V3_SWARMIT_H */
