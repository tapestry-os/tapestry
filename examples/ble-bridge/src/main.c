/*
 * ble-bridge — joins Tapestry's BLE robots to a host relay over UART
 * (nRF54L15: Nordic DK or Murata Type 2NR EVK).
 *
 * The bridge is a radio for the host, not an element: it never interprets
 * frames. It hears every Tapestry gossip and fact advertisement and writes
 * it to the UART, and it advertises whatever frames the host gives it, the
 * way the robots themselves do (transceiver_ble.c), so to a BLE robot the
 * robots behind the host look like more BLE robots. The host side is
 * examples/element/dotbot/tools/tapestry_relay.py --ble-bridge.
 *
 * Lines, ASCII, one frame each, '\n'-terminated:
 *
 *   bridge -> host   R,<kind>,<rssi>,<hex>
 *   host -> bridge   A,<slot>,<kind>,<hex>
 *
 *   kind  G gossip or discovery frame (TAPESTRY_GOSSIP_WIRE_SIZE bytes),
 *         F fact frame (TAPESTRY_FACT_WIRE_SIZE bytes)
 *   slot  G: the gossip set to advertise on, 0..BRIDGE_SLOTS-1, one per
 *         remote robot (the host assigns them); F: ignored
 *   hex   the frame, as the robots put it after the company id and type
 *
 * A gossip slot advertises its frame continuously, as a robot does, and
 * stops when the host has not refreshed it for SLOT_TIMEOUT_MS (that robot
 * left). A fact frame is burst for FACT_ADV_EVENTS events, as
 * transceiver_ble.c does. Lines starting with '#' are the bridge's own
 * (banner, errors, a stats line every few seconds); the host prints them.
 *
 * Repeats: a robot's advertising controller re-sends one payload every
 * ~100 ms until the robot changes it (every GOSSIP_INTERVAL_MS, since
 * update_seq moves). The bridge forwards a payload again only after
 * REPEAT_MS, which keeps a robot's unchanging discovery beacon alive for
 * the far side's auto-ID window without flooding the UART.
 */

#include <stdarg.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/atomic.h>

#include <tapestry/wire.h>
#include <tapestry/csm.h>

/* Bump when the line layout above changes; the host checks it. */
#define LINE_FORMAT_VERSION 1

#define BRIDGE_SLOTS     (CONFIG_BT_EXT_ADV_MAX_ADV_SET - 1)   /* + the fact set */
#define SLOT_TIMEOUT_MS  3000
#define FACT_ADV_EVENTS  3u
#define REPEAT_MS        400
#define STATS_PERIOD_MS  5000
#define SEEN_ENTRIES     32       /* distinct payloads remembered for REPEAT_MS */
#define LINE_MAX         (16 + 2 * TAPESTRY_FACT_WIRE_SIZE)

#define MFR_OFF_FRAME    3        /* company id (2), type (1) */
#define GOSSIP_MFR_SIZE  (MFR_OFF_FRAME + TAPESTRY_GOSSIP_WIRE_SIZE)
#define FACT_MFR_SIZE    (MFR_OFF_FRAME + TAPESTRY_FACT_WIRE_SIZE)

BUILD_ASSERT(BRIDGE_SLOTS >= 1, "CONFIG_BT_EXT_ADV_MAX_ADV_SET must be >= 2");

static const struct device *const uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led0), gpios, {0});

/* ── Output: ring buffer drained by a low-priority writer ─────────────────── */

RING_BUF_DECLARE(s_out, 8192);
static struct k_spinlock s_out_lock;
static K_SEM_DEFINE(s_out_sem, 0, 1);

static atomic_t s_heard;      /* Tapestry frames heard              */
static atomic_t s_forwarded;  /* ...written to the host             */
static atomic_t s_dropped;    /* lines lost to a full ring buffer   */
static atomic_t s_cmds;       /* frames the host gave us            */
static atomic_t s_bad_cmds;   /* malformed or unusable host lines   */

static void emit(const char *line, size_t len)
{
	k_spinlock_key_t key = k_spin_lock(&s_out_lock);

	if (ring_buf_space_get(&s_out) >= len) {
		ring_buf_put(&s_out, (const uint8_t *)line, len);
	} else {
		atomic_inc(&s_dropped);
	}
	k_spin_unlock(&s_out_lock, key);
	k_sem_give(&s_out_sem);
}

static void emitf(const char *fmt, ...)
{
	char line[160];
	va_list ap;

	va_start(ap, fmt);
	int n = vsnprintk(line, sizeof(line), fmt, ap);
	va_end(ap);
	if (n > 0) {
		emit(line, MIN((size_t)n, sizeof(line) - 1));
	}
}

static void writer_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	uint8_t chunk[64];

	for (;;) {
		k_sem_take(&s_out_sem, K_FOREVER);
		for (;;) {
			k_spinlock_key_t key = k_spin_lock(&s_out_lock);
			uint32_t n = ring_buf_get(&s_out, chunk, sizeof(chunk));

			k_spin_unlock(&s_out_lock, key);
			if (n == 0) {
				break;
			}
			for (uint32_t i = 0; i < n; i++) {
				uart_poll_out(uart, chunk[i]);
			}
		}
	}
}

K_THREAD_DEFINE(s_writer, 1024, writer_fn, NULL, NULL, NULL,
		K_LOWEST_APPLICATION_THREAD_PRIO, 0, 0);

/* ── Scan: forward Tapestry frames ────────────────────────────────────────── */

/* Payloads forwarded recently (FNV-1a of kind + frame), so the ~10 Hz
 * re-advertisements of one payload reach the host once per REPEAT_MS.
 * Touched only from the BT RX thread. */
static struct {
	uint32_t hash;
	int64_t  at_ms;
} s_seen[SEEN_ENTRIES];

static bool recently_forwarded(uint32_t hash, int64_t now)
{
	int oldest = 0;

	for (int i = 0; i < SEEN_ENTRIES; i++) {
		if (s_seen[i].hash == hash && s_seen[i].at_ms != 0) {
			if (now - s_seen[i].at_ms < REPEAT_MS) {
				return true;
			}
			s_seen[i].at_ms = now;
			return false;
		}
		if (s_seen[i].at_ms < s_seen[oldest].at_ms) {
			oldest = i;
		}
	}
	s_seen[oldest].hash = hash;
	s_seen[oldest].at_ms = now;
	return false;
}

static uint32_t fnv1a(char kind, const uint8_t *p, size_t n)
{
	uint32_t h = 2166136261u ^ (uint8_t)kind;

	h *= 16777619u;
	for (size_t i = 0; i < n; i++) {
		h = (h ^ p[i]) * 16777619u;
	}
	return h;
}

struct mfr_ctx {
	const uint8_t *frame;
	size_t len;
	char kind;
};

static bool find_tapestry_frame(struct bt_data *ad, void *user_data)
{
	struct mfr_ctx *ctx = user_data;

	if (ad->type != BT_DATA_MANUFACTURER_DATA || ad->data_len < MFR_OFF_FRAME ||
	    ad->data[0] != TAPESTRY_BLE_COMPANY_ID_LO ||
	    ad->data[1] != TAPESTRY_BLE_COMPANY_ID_HI) {
		return true;
	}
	if (ad->data[2] == TAPESTRY_MSG_GOSSIP && ad->data_len >= GOSSIP_MFR_SIZE) {
		ctx->kind = 'G';
		ctx->len = TAPESTRY_GOSSIP_WIRE_SIZE;
	} else if (ad->data[2] == TAPESTRY_MSG_FACT && ad->data_len >= FACT_MFR_SIZE) {
		ctx->kind = 'F';
		ctx->len = TAPESTRY_FACT_WIRE_SIZE;
	} else {
		return true;   /* a robot's debug set, or something newer */
	}
	ctx->frame = ad->data + MFR_OFF_FRAME;
	return false;
}

static void scan_recv(const struct bt_le_scan_recv_info *info,
		      struct net_buf_simple *buf)
{
	struct mfr_ctx ctx = {0};

	if (BT_HCI_LE_ADV_EVT_TYPE_DATA_STATUS(info->adv_props) !=
	    BT_HCI_LE_ADV_EVT_TYPE_DATA_STATUS_COMPLETE) {
		return;
	}
	bt_data_parse(buf, find_tapestry_frame, &ctx);
	if (ctx.frame == NULL) {
		return;
	}
	atomic_inc(&s_heard);
	if (recently_forwarded(fnv1a(ctx.kind, ctx.frame, ctx.len), k_uptime_get())) {
		return;
	}

	static const char hex[] = "0123456789abcdef";
	char line[LINE_MAX];
	int n = snprintk(line, sizeof(line), "R,%c,%d,", ctx.kind, info->rssi);

	for (size_t i = 0; i < ctx.len; i++) {
		line[n++] = hex[ctx.frame[i] >> 4];
		line[n++] = hex[ctx.frame[i] & 0xFu];
	}
	line[n++] = '\n';
	emit(line, (size_t)n);
	atomic_inc(&s_forwarded);
}

static struct bt_le_scan_cb scan_cb = {
	.recv = scan_recv,
};

/* ── Advertise: frames from the host ──────────────────────────────────────── */

struct adv_slot {
	struct bt_le_ext_adv *adv;
	uint8_t mfr[FACT_MFR_SIZE];
	struct bt_data ad;
	int64_t refreshed_ms;
	bool running;
};

static struct adv_slot s_gossip[BRIDGE_SLOTS];
static struct adv_slot s_fact;

static int slot_create(struct adv_slot *s, uint8_t type, size_t frame_len,
		       const struct bt_le_adv_param *param)
{
	s->mfr[0] = TAPESTRY_BLE_COMPANY_ID_LO;
	s->mfr[1] = TAPESTRY_BLE_COMPANY_ID_HI;
	s->mfr[2] = type;
	s->ad.type = BT_DATA_MANUFACTURER_DATA;
	s->ad.data_len = (uint8_t)(MFR_OFF_FRAME + frame_len);
	s->ad.data = s->mfr;
	return bt_le_ext_adv_create(param, NULL, &s->adv);
}

static void advertise_gossip(int slot, const uint8_t *frame)
{
	struct adv_slot *s = &s_gossip[slot];

	memcpy(s->mfr + MFR_OFF_FRAME, frame, TAPESTRY_GOSSIP_WIRE_SIZE);
	int err = bt_le_ext_adv_set_data(s->adv, &s->ad, 1, NULL, 0);

	if (err == 0 && !s->running) {
		err = bt_le_ext_adv_start(s->adv, BT_LE_EXT_ADV_START_DEFAULT);
		s->running = (err == 0);
	}
	if (err) {
		emitf("# error slot %d adv %d\n", slot, err);
		atomic_inc(&s_bad_cmds);
		return;
	}
	s->refreshed_ms = k_uptime_get();
}

static void advertise_fact(const uint8_t *frame)
{
	const struct bt_le_ext_adv_start_param start = {
		.timeout = 0,
		.num_events = FACT_ADV_EVENTS,
	};

	/* A burst still running is cut short and restarted with the newer frame. */
	(void)bt_le_ext_adv_stop(s_fact.adv);
	memcpy(s_fact.mfr + MFR_OFF_FRAME, frame, TAPESTRY_FACT_WIRE_SIZE);
	int err = bt_le_ext_adv_set_data(s_fact.adv, &s_fact.ad, 1, NULL, 0);

	if (err == 0) {
		err = bt_le_ext_adv_start(s_fact.adv, &start);
	}
	if (err) {
		emitf("# error fact adv %d\n", err);
		atomic_inc(&s_bad_cmds);
	}
}

static void expire_slots(void)
{
	int64_t now = k_uptime_get();

	for (int i = 0; i < BRIDGE_SLOTS; i++) {
		struct adv_slot *s = &s_gossip[i];

		if (s->running && now - s->refreshed_ms > SLOT_TIMEOUT_MS) {
			(void)bt_le_ext_adv_stop(s->adv);
			s->running = false;
			emitf("# slot %d idle, stopped\n", i);
		}
	}
}

/* ── Input: host lines, assembled in the UART interrupt ───────────────────── */

K_MSGQ_DEFINE(s_cmd_q, LINE_MAX, 8, 1);

static void uart_isr(const struct device *dev, void *user_data)
{
	static char line[LINE_MAX];
	static size_t len;
	static bool overlong;

	ARG_UNUSED(user_data);
	while (uart_irq_update(dev) && uart_irq_rx_ready(dev)) {
		uint8_t c;

		while (uart_fifo_read(dev, &c, 1) == 1) {
			if (c == '\r') {
				continue;
			}
			if (c != '\n') {
				if (len < sizeof(line) - 1) {
					line[len++] = (char)c;
				} else {
					overlong = true;
				}
				continue;
			}
			if (len > 0 && !overlong) {
				line[len] = '\0';
				if (k_msgq_put(&s_cmd_q, line, K_NO_WAIT) != 0) {
					atomic_inc(&s_bad_cmds);
				}
			} else if (overlong) {
				atomic_inc(&s_bad_cmds);
			}
			len = 0;
			overlong = false;
		}
	}
}

static int hex_nibble(char c)
{
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
	if (c >= 'a' && c <= 'f') {
		return c - 'a' + 10;
	}
	if (c >= 'A' && c <= 'F') {
		return c - 'A' + 10;
	}
	return -1;
}

/* "A,<slot>,<kind>,<hex>" -> advertise; anything else is counted and dropped. */
static void handle_command(const char *line)
{
	uint8_t frame[TAPESTRY_FACT_WIRE_SIZE];
	char *end;

	if (line[0] != 'A' || line[1] != ',') {
		atomic_inc(&s_bad_cmds);
		return;
	}
	long slot = strtol(line + 2, &end, 10);

	if (end[0] != ',' || (end[1] != 'G' && end[1] != 'F') || end[2] != ',') {
		atomic_inc(&s_bad_cmds);
		return;
	}
	char kind = end[1];
	const char *hex = end + 3;
	size_t want = (kind == 'G') ? TAPESTRY_GOSSIP_WIRE_SIZE : TAPESTRY_FACT_WIRE_SIZE;

	if (strlen(hex) != 2 * want) {
		atomic_inc(&s_bad_cmds);
		return;
	}
	for (size_t i = 0; i < want; i++) {
		int hi = hex_nibble(hex[2 * i]);
		int lo = hex_nibble(hex[2 * i + 1]);

		if (hi < 0 || lo < 0) {
			atomic_inc(&s_bad_cmds);
			return;
		}
		frame[i] = (uint8_t)((hi << 4) | lo);
	}
	atomic_inc(&s_cmds);
	if (kind == 'F') {
		advertise_fact(frame);
	} else if (slot >= 0 && slot < BRIDGE_SLOTS) {
		advertise_gossip((int)slot, frame);
	} else {
		emitf("# error slot %ld out of range 0..%d\n", slot, BRIDGE_SLOTS - 1);
		atomic_inc(&s_bad_cmds);
	}
}

int main(void)
{
	emitf("# tapestry-ble-bridge fmt=%d wire=%u slots=%d\n", LINE_FORMAT_VERSION,
	      TAPESTRY_WIRE_VERSION, BRIDGE_SLOTS);

	if (led.port != NULL && gpio_is_ready_dt(&led)) {
		gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	}

	int err = bt_enable(NULL);
	if (err) {
		emitf("# error bt_enable %d\n", err);
		return 0;
	}

	/* opt=0: a per-set random address, as the robots use (transceiver_ble.c
	 * explains why not the identity address). */
	for (int i = 0; i < BRIDGE_SLOTS; i++) {
		err = slot_create(&s_gossip[i], TAPESTRY_MSG_GOSSIP,
				  TAPESTRY_GOSSIP_WIRE_SIZE, BT_LE_EXT_ADV_NCONN);
		if (err) {
			emitf("# error gossip set %d create %d\n", i, err);
			return 0;
		}
	}
	err = slot_create(&s_fact, TAPESTRY_MSG_FACT, TAPESTRY_FACT_WIRE_SIZE,
			  BT_LE_ADV_PARAM(BT_LE_ADV_OPT_EXT_ADV,
					  BT_GAP_ADV_FAST_INT_MIN_1,
					  BT_GAP_ADV_FAST_INT_MAX_1, NULL));
	if (err) {
		emitf("# error fact set create %d\n", err);
		return 0;
	}

	bt_le_scan_cb_register(&scan_cb);
	const struct bt_le_scan_param param = {
		.type     = BT_LE_SCAN_TYPE_PASSIVE,
		.options  = BT_LE_SCAN_OPT_NONE,
		.interval = BT_GAP_SCAN_FAST_INTERVAL,
		.window   = BT_GAP_SCAN_FAST_INTERVAL,
	};

	err = bt_le_scan_start(&param, NULL);
	if (err) {
		emitf("# error bt_le_scan_start %d\n", err);
		return 0;
	}

	uart_irq_callback_user_data_set(uart, uart_isr, NULL);
	uart_irq_rx_enable(uart);
	emitf("# ready\n");

	int64_t next_stats = k_uptime_get() + STATS_PERIOD_MS;
	char line[LINE_MAX];

	for (;;) {
		if (k_msgq_get(&s_cmd_q, line, K_MSEC(100)) == 0) {
			handle_command(line);
		}
		expire_slots();
		if (k_uptime_get() >= next_stats) {
			next_stats += STATS_PERIOD_MS;
			int active = 0;

			for (int i = 0; i < BRIDGE_SLOTS; i++) {
				active += s_gossip[i].running ? 1 : 0;
			}
			emitf("# stats heard=%ld forwarded=%ld cmds=%ld bad=%ld "
			      "dropped=%ld slots=%d\n",
			      atomic_set(&s_heard, 0), atomic_set(&s_forwarded, 0),
			      atomic_set(&s_cmds, 0), atomic_get(&s_bad_cmds),
			      atomic_get(&s_dropped), active);
			if (led.port != NULL) {
				gpio_pin_toggle_dt(&led);
			}
		}
	}
	return 0;
}
