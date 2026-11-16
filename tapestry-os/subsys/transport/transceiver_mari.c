/*
 * transceiver_mari.c — see transceiver_mari.h.
 *
 * RX: the IPC interrupt hands each Mari payload to
 * transceiver_mari_rx_payload(), which unpacks a relay bundle into one small
 * queue per frame kind; rx()/rx_fact() pop them in thread context (gossip.c's
 * drain). TX: one frame per Mari uplink, via SwarmIT.
 */

#include "transceiver_mari.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include <nrf.h>
#include <tapestry/wire.h>

#include "swarmit.h"

#define FRAME_MAX   64u      /* >= TAPESTRY_FACT_WIRE_SIZE (53 + auth tag) */
#define QUEUE_LEN   8u       /* power of two */
#define TX_MAX      (2u + FRAME_MAX)

_Static_assert(TAPESTRY_GOSSIP_WIRE_SIZE <= FRAME_MAX, "gossip frame fits a slot");
_Static_assert(TAPESTRY_FACT_WIRE_SIZE   <= FRAME_MAX, "fact frame fits a slot");

typedef struct {
    uint8_t  len[QUEUE_LEN];
    uint8_t  data[QUEUE_LEN][FRAME_MAX];
    volatile uint32_t head;  /* written by the IPC interrupt */
    volatile uint32_t tail;  /* written by thread context    */
} frame_queue_t;

static frame_queue_t q_gossip;
static frame_queue_t q_fact;
static uint32_t      own_src;      /* low 32 bits of our device id */
static transceiver_mari_stats_t stats;

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

/* Interrupt context. */
static void queue_push(frame_queue_t *q, const uint8_t *data, size_t len)
{
    if (len == 0u || len > FRAME_MAX) {
        stats.rx_malformed++;
        return;
    }
    uint32_t head = q->head;
    if (head - q->tail >= QUEUE_LEN) {
        stats.rx_overflow++;
        return;
    }
    uint32_t slot = head & (QUEUE_LEN - 1u);
    memcpy(q->data[slot], data, len);
    q->len[slot] = (uint8_t)len;
    __DMB();                       /* slot complete before it is published */
    q->head = head + 1u;
    stats.rx_frames++;
}

/* Thread context. */
static int queue_pop(frame_queue_t *q, uint8_t *buf, uint16_t max_len)
{
    uint32_t tail = q->tail;
    if (tail == q->head) {
        return 0;
    }
    __DMB();                       /* read the slot only after seeing head */
    uint32_t slot = tail & (QUEUE_LEN - 1u);
    uint16_t len  = q->len[slot];
    if (len > max_len) {
        len = max_len;
    }
    memcpy(buf, q->data[slot], len);
    __DMB();
    q->tail = tail + 1u;
    return (int)len;
}

bool transceiver_mari_rx_payload(const uint8_t *data, size_t length)
{
    if (length < 2u || data[0] != TAPESTRY_MARI_PAYLOAD_TYPE) {
        return false;
    }
    if (data[1] != TAPESTRY_MARI_KIND_BUNDLE) {
        stats.rx_malformed++;      /* only the relay talks to us */
        return true;
    }
    size_t pos = 2u;
    while (pos + 6u <= length) {
        uint8_t  kind = data[pos];
        uint8_t  len  = data[pos + 1u];
        uint32_t src  = le32(&data[pos + 2u]);
        pos += 6u;
        if (pos + len > length) {
            stats.rx_malformed++;
            break;
        }
        if (src == own_src) {
            stats.rx_own++;
        } else if (kind == TAPESTRY_MARI_KIND_GOSSIP) {
            queue_push(&q_gossip, &data[pos], len);
        } else if (kind == TAPESTRY_MARI_KIND_FACT) {
            queue_push(&q_fact, &data[pos], len);
        } else {
            stats.rx_malformed++;
        }
        pos += len;
    }
    return true;
}

static int send_frame(uint8_t kind, const uint8_t *data, uint16_t len)
{
    if (len > FRAME_MAX) {
        return -1;
    }
    uint8_t buf[TX_MAX];
    buf[0] = TAPESTRY_MARI_PAYLOAD_TYPE;
    buf[1] = kind;
    memcpy(&buf[2], data, len);
    swarmit_send_raw_data(buf, (uint8_t)(len + 2u));
    stats.tx_frames++;
    return 0;
}

static int mari_init(void)
{
    own_src = (uint32_t)swarmit_read_device_id();
    return 0;
}

static int mari_tx(const uint8_t *data, uint16_t len)
{
    return send_frame(TAPESTRY_MARI_KIND_GOSSIP, data, len);
}

static int mari_rx(uint8_t *buf, uint16_t max_len)
{
    return queue_pop(&q_gossip, buf, max_len);
}

static int mari_tx_fact(const uint8_t *data, uint16_t len)
{
    return send_frame(TAPESTRY_MARI_KIND_FACT, data, len);
}

static int mari_rx_fact(uint8_t *buf, uint16_t max_len)
{
    return queue_pop(&q_fact, buf, max_len);
}

static void mari_set_power(float level)
{
    (void)level;               /* the network core owns the radio */
}

void transceiver_mari_get_stats(transceiver_mari_stats_t *out)
{
    *out = stats;
}

const tapestry_transceiver_t transceiver_mari = {
    .type      = TRANSCEIVER_TYPE_MARI,
    .init      = mari_init,
    .tx        = mari_tx,
    .rx        = mari_rx,
    .set_power = mari_set_power,
    .tx_fact   = mari_tx_fact,
    .rx_fact   = mari_rx_fact,
};
