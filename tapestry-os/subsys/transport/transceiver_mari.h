/*
 * transceiver_mari.h — Tapestry gossip over a Mari network, from a DotBot v3
 * SwarmIT sandbox image (CONFIG_TAPESTRY_TRANSCEIVER_MARI, set by the
 * DotBot build; there is no Zephyr Kconfig for it).
 *
 * Mari is a star: a node's uplink reaches only the gateway. A host relay
 * (examples/element/dotbot/tools/tapestry_relay.py) re-broadcasts what it
 * hears, bundled, so every robot hears every other one.
 *
 * Payloads (first byte = Mari payload type TAPESTRY_MARI_PAYLOAD_TYPE, 0x54
 * 'T' — clear of PyDotBot's 0x00-0x11/0xFA, SwarmIT's 0x80-0x8F/0xA3 and
 * Mari's own 0x9C):
 *
 *   uplink   [0x54][kind][frame]                   one frame, sender in Mari's header
 *   downlink [0x54]['B']{ [kind][len][src:4][frame] }...   relay bundle, broadcast
 *
 *   kind  'G' gossip / discovery frame, 'F' fact frame
 *   src   low 32 bits of the sender's 64-bit device id (little-endian), so a
 *         robot drops its own frames when the bundle echoes them back
 */

#ifndef TAPESTRY_TRANSCEIVER_MARI_H
#define TAPESTRY_TRANSCEIVER_MARI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tapestry/transceiver.h>

#define TAPESTRY_MARI_PAYLOAD_TYPE 0x54u
#define TAPESTRY_MARI_KIND_GOSSIP  'G'
#define TAPESTRY_MARI_KIND_FACT    'F'
#define TAPESTRY_MARI_KIND_BUNDLE  'B'

extern const tapestry_transceiver_t transceiver_mari;

/* Hand one received Mari payload to the transceiver; call from the app's
 * IPC interrupt via swarmit_ipc_isr(). Payloads of other types are ignored
 * and false is returned, so the app can route them elsewhere. */
bool transceiver_mari_rx_payload(const uint8_t *data, size_t length);

/* Frames received and dropped since boot (diagnostics). */
typedef struct {
    uint32_t rx_frames;     /* sub-frames queued */
    uint32_t rx_own;        /* own echoes skipped */
    uint32_t rx_overflow;   /* queue full, frame lost */
    uint32_t rx_malformed;
    uint32_t tx_frames;
} transceiver_mari_stats_t;
void transceiver_mari_get_stats(transceiver_mari_stats_t *out);

#endif /* TAPESTRY_TRANSCEIVER_MARI_H */
