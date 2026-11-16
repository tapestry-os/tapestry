/*
 * Host tests for transceiver_mari.c. GOLDEN is the bundle
 * examples/element/dotbot/tools/test_tapestry_relay.py asserts the relay
 * builds, written out the same way here: relay and robots agree byte for byte.
 */

#include <string.h>
#include <zephyr/ztest.h>

#include "transceiver_mari.h"

#define ROBOT_A 0xAFAA808B9905E774ull
#define ROBOT_B 0x1122334455667788ull
#define OTHER   0x0102030405060708ull

/* ── SwarmIT stubs ───────────────────────────────────────────────────────── */

static uint64_t s_device_id;
static uint8_t  s_sent[256];
static uint8_t  s_sent_len;
static unsigned s_sends;

void swarmit_send_raw_data(const uint8_t *packet, uint8_t length)
{
    memcpy(s_sent, packet, length);
    s_sent_len = length;
    s_sends++;
}

uint64_t swarmit_read_device_id(void)
{
    return s_device_id;
}

/* ── helpers ─────────────────────────────────────────────────────────────── */

static size_t put_subframe(uint8_t *out, uint8_t kind, uint64_t src,
                           uint8_t first, uint8_t len)
{
    out[0] = kind;
    out[1] = len;
    for (int i = 0; i < 4; i++) {
        out[2 + i] = (uint8_t)(src >> (8 * i));    /* low 32 bits, little-endian */
    }
    for (uint8_t i = 0; i < len; i++) {
        out[6 + i] = (uint8_t)(first + i);
    }
    return 6u + len;
}

/* [0x54]['B'] + gossip from A (bytes 0..47) + fact from B (0xA0..0xD4). */
static size_t golden(uint8_t *out)
{
    size_t n = 0;
    out[n++] = 0x54;
    out[n++] = 'B';
    n += put_subframe(&out[n], 'G', ROBOT_A, 0x00, 48);
    n += put_subframe(&out[n], 'F', ROBOT_B, 0xA0, 53);
    return n;
}

static void boot_as(uint64_t id)
{
    s_device_id = id;
    s_sends = 0;
    zassert_equal(transceiver_mari.init(), 0);
    uint8_t buf[64];   /* drain anything a previous test left queued */
    while (transceiver_mari.rx(buf, sizeof(buf)) > 0) { }
    while (transceiver_mari.rx_fact(buf, sizeof(buf)) > 0) { }
}

static void assert_counting(const uint8_t *buf, int len, uint8_t first, int expect_len)
{
    zassert_equal(len, expect_len, "frame length %d", len);
    for (int i = 0; i < len; i++) {
        zassert_equal(buf[i], (uint8_t)(first + i), "byte %d", i);
    }
}

/* ── tests ───────────────────────────────────────────────────────────────── */

ZTEST(transceiver_mari, test_golden_bundle_is_unpacked_by_kind)
{
    boot_as(OTHER);
    uint8_t bundle[256];
    size_t n = golden(bundle);
    zassert_equal(n, 115u, "same size as the relay's golden bundle");
    zassert_true(transceiver_mari_rx_payload(bundle, n));

    uint8_t buf[64];
    assert_counting(buf, transceiver_mari.rx(buf, sizeof(buf)), 0x00, 48);
    assert_counting(buf, transceiver_mari.rx_fact(buf, sizeof(buf)), 0xA0, 53);
    zassert_equal(transceiver_mari.rx(buf, sizeof(buf)), 0, "nothing else queued");
    zassert_equal(transceiver_mari.rx_fact(buf, sizeof(buf)), 0);
}

ZTEST(transceiver_mari, test_own_frames_are_dropped)
{
    boot_as(ROBOT_A);                         /* the gossip in GOLDEN is ours */
    transceiver_mari_stats_t before, after;
    transceiver_mari_get_stats(&before);
    uint8_t bundle[256];
    transceiver_mari_rx_payload(bundle, golden(bundle));
    transceiver_mari_get_stats(&after);

    uint8_t buf[64];
    zassert_equal(transceiver_mari.rx(buf, sizeof(buf)), 0, "own gossip not delivered");
    zassert_equal(transceiver_mari.rx_fact(buf, sizeof(buf)), 53, "peer's fact delivered");
    zassert_equal(after.rx_own - before.rx_own, 1u);
}

ZTEST(transceiver_mari, test_other_payload_types_are_left_to_the_app)
{
    boot_as(OTHER);
    uint8_t advert[43] = { 0x06 };           /* a DotBot advertisement */
    zassert_false(transceiver_mari_rx_payload(advert, sizeof(advert)));
    uint8_t buf[64];
    zassert_equal(transceiver_mari.rx(buf, sizeof(buf)), 0);
}

ZTEST(transceiver_mari, test_queue_overflow_drops_and_counts)
{
    boot_as(OTHER);
    transceiver_mari_stats_t before, after;
    transceiver_mari_get_stats(&before);
    for (int i = 0; i < 10; i++) {           /* the gossip queue holds 8 */
        uint8_t bundle[64] = { 0x54, 'B' };
        size_t n = 2 + put_subframe(&bundle[2], 'G', ROBOT_B, (uint8_t)i, 20);
        transceiver_mari_rx_payload(bundle, n);
    }
    transceiver_mari_get_stats(&after);
    zassert_equal(after.rx_overflow - before.rx_overflow, 2u);

    uint8_t buf[64];
    for (int i = 0; i < 8; i++) {            /* the first eight, in order */
        zassert_equal(transceiver_mari.rx(buf, sizeof(buf)), 20);
        zassert_equal(buf[0], (uint8_t)i);
    }
    zassert_equal(transceiver_mari.rx(buf, sizeof(buf)), 0);
}

ZTEST(transceiver_mari, test_truncated_subframe_is_malformed)
{
    boot_as(OTHER);
    transceiver_mari_stats_t before, after;
    transceiver_mari_get_stats(&before);
    uint8_t bundle[256];
    size_t n = golden(bundle);
    transceiver_mari_rx_payload(bundle, n - 10);   /* the fact is cut short */
    transceiver_mari_get_stats(&after);

    uint8_t buf[64];
    zassert_equal(transceiver_mari.rx(buf, sizeof(buf)), 48, "complete gossip kept");
    zassert_equal(transceiver_mari.rx_fact(buf, sizeof(buf)), 0, "partial fact dropped");
    zassert_equal(after.rx_malformed - before.rx_malformed, 1u);
}

ZTEST(transceiver_mari, test_uplink_framing)
{
    boot_as(OTHER);
    uint8_t frame[48];
    for (int i = 0; i < 48; i++) {
        frame[i] = (uint8_t)i;
    }
    zassert_equal(transceiver_mari.tx(frame, sizeof(frame)), 0);
    zassert_equal(s_sends, 1u);
    zassert_equal(s_sent_len, 50u);
    zassert_equal(s_sent[0], 0x54);
    zassert_equal(s_sent[1], 'G');
    zassert_mem_equal(&s_sent[2], frame, sizeof(frame));

    zassert_equal(transceiver_mari.tx_fact(frame, 20), 0);
    zassert_equal(s_sent[1], 'F');
    zassert_equal(s_sent_len, 22u);
}

ZTEST_SUITE(transceiver_mari, NULL, NULL, NULL, NULL, NULL);
