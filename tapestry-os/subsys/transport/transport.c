/*
 * tapestry-os/subsys/transport/transport.c
 * Tapestry L3 transport multiplexer
 *
 * Implements <tapestry/transport.h>.  Registers the active transceiver
 * backends into the gossip framing layer and routes telemetry to the
 * appropriate channel.
 *
 * To add a new medium: create transceiver_<medium>.c, declare the vtable in
 * transceiver_<medium>.h, and register it below under the appropriate Kconfig
 * guard.  No changes to transport.h or any caller.
 *
 *   CONFIG_BT              → transceiver_ble.c  (BLE advertising / scan)
 *   CONFIG_NETWORKING      → transceiver_udp.c + net_init.c  (UDP broadcast)
 *   CONFIG_TAPESTRY_TRANSCEIVER_UART → transceiver_uart.c  (wired serial bus)
 *   CONFIG_TAPESTRY_TRANSCEIVER_MARI → transceiver_mari.c  (DotBot, Mari + host relay)
 *   Any combination        → all matching backends; gossip_drain merges frames
 * Telemetry routing:
 *   CONFIG_NETWORKING → UDP unicast to collector (every cycle)
 *   BLE-only          → serial CSV to stdout (throttled to GOSSIP_INTERVAL_MS)
 */

#include <tapestry/transport.h>
#include <tapestry/csm.h>
#include "gossip.h"
#include "auto_id_nonce.h"

#ifdef CONFIG_HWINFO
#include <zephyr/drivers/hwinfo.h>
#endif

#include <string.h>

#ifdef CONFIG_NETWORKING
#include "transceiver_udp.h"
#include "net_init.h"
#endif

#ifdef CONFIG_BT
#include "transceiver_ble.h"
#endif

#ifdef CONFIG_TAPESTRY_TRANSCEIVER_SYSLINK
#include "transceiver_syslink_p2p.h"
#endif

#ifdef CONFIG_TAPESTRY_TRANSCEIVER_UART
#include "transceiver_uart.h"
#endif

#ifdef CONFIG_TAPESTRY_TRANSCEIVER_MARI
#include "transceiver_mari.h"
#endif

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(transport, LOG_LEVEL_INF);

/* ── Transceiver registry ────────────────────────────────────────────────── */

#define MAX_TRANSCEIVERS 8

static const tapestry_transceiver_t *active[MAX_TRANSCEIVERS];
static int n_active;

/* ── Private state ───────────────────────────────────────────────────────── */

#ifndef CONFIG_TAPESTRY_AUTO_ID_WINDOW_MS
#define CONFIG_TAPESTRY_AUTO_ID_WINDOW_MS 4000
#endif

/* How long a nonce must stay silent after a new claimed id appears before
 * its owner is taken to be that claimant (see transport_negotiate_id()).
 * Long enough that a live co-booter's beacons are heard again even on
 * lossy one-shot media (~7 Hz at ~35% delivery: miss ≈ 0.65^14). */
#ifndef AUTO_ID_CLAIM_SETTLE_MS
#define AUTO_ID_CLAIM_SETTLE_MS 2000u
#endif

#ifndef CONFIG_NETWORKING
static uint32_t serial_metric_accum_ms;
#endif

/* Outcome of the most recent auto-ID window, retained so it can be
 * re-logged long after the window (console-less boots lose the live log). */
static struct {
    uint32_t beacons_tx;
    uint32_t nonces_heard;
    uint32_t ids_running;
} s_neg;

/* ── transport_init ──────────────────────────────────────────────────────── */

int transport_init(void)
{
    n_active = 0;

#ifdef CONFIG_NETWORKING
    /*
     * Network bring-up is bounded (CONFIG_TAPESTRY_NET_CONNECT_TIMEOUT_MS) and
     * a failure here is NOT fatal on its own.  This runs before every other
     * transceiver is registered, so treating it as fatal took the entire
     * transport layer down with it: an element with a perfectly good wired bus
     * and an unplugged Ethernet cable would never bring the bus up at all, and
     * would hang before saying so.  Whether the element actually has a way to
     * talk is decided by the n_active check after the init loop below.
     */
    if (net_connect() == 0) {
        active[n_active++] = &transceiver_udp;
    } else {
        LOG_ERR("network bring-up failed — UDP gossip and UDP telemetry are off");
    }
#endif

#ifdef CONFIG_BT
    active[n_active++] = &transceiver_ble;
#endif

#ifdef CONFIG_TAPESTRY_TRANSCEIVER_SYSLINK
    active[n_active++] = &transceiver_syslink_p2p;
#endif

#ifdef CONFIG_TAPESTRY_TRANSCEIVER_UART
    active[n_active++] = &transceiver_uart;
#endif

#ifdef CONFIG_TAPESTRY_TRANSCEIVER_MARI
    active[n_active++] = &transceiver_mari;   /* DotBot: Mari via the host relay */
#endif



    /*
     * Bring each backend up, keeping only those that succeed.  A transceiver
     * whose init() failed must not stay in the registry — gossip_send() would
     * go on to call tx() on hardware that was never initialised, which on some
     * backends means touching an unconfigured peripheral.
     */
    int n_ready = 0;
    for (int i = 0; i < n_active; i++) {
        int ret = active[i]->init();
        if (ret == 0) {
            active[n_ready++] = active[i];
        } else {
            LOG_WRN("transceiver type=%d init failed: %d — peers on this medium "
                    "will not be heard", (int)active[i]->type, ret);
        }
    }
    n_active = n_ready;

    if (n_active == 0) {
        LOG_ERR("no transport came up — this element cannot gossip");
        return -1;
    }

    gossip_register_transceivers(active, n_active);

#ifndef CONFIG_NETWORKING
    printk("HEADER,uptime_ms,element_id,fresh_ratio,quorum_state,role,"
           "leader_id,election_count,mean_age_ms\n");
    serial_metric_accum_ms = GOSSIP_INTERVAL_MS;
#endif

    return 0;
}

/* ── transport_send ──────────────────────────────────────────────────────── */

void transport_send(const element_state_t *own_state, uint8_t qos_tier)
{
    gossip_send(own_state, qos_tier);
}

/* ── transport_drain ─────────────────────────────────────────────────────── */

int transport_drain(world_model_t *wm, element_id_t own_id)
{
    int n = gossip_drain(wm, own_id);   /* also runs the shared-fact duties */
    gossip_relay_flush();
    return n;
}

bool transport_poll_directive(element_id_t own_id,
                              tapestry_directive_frame_t *out)
{
    return gossip_poll_directive(out, own_id);
}

/* ── transport_negotiate_id ──────────────────────────────────────────────── */

static uint32_t hw_nonce(void)
{
#ifdef CONFIG_HWINFO
    uint8_t buf[32] = {0};   /* the longest device id any hwinfo driver returns */
    ssize_t len = hwinfo_get_device_id(buf, sizeof(buf));
    if (len > 0) {
        return auto_id_nonce_from_id(buf, (size_t)len);
    }
#endif
    /* hwinfo unavailable — salt with uptime to avoid all-zero ties */
    return (uint32_t)k_uptime_get() ^ 0xA5A5A5A5u;
}

element_id_t transport_negotiate_id(int *n_total_out)
{
    /* Discovery beacons are re-sent far faster than normal gossip: on
     * one-shot media each send is a single unacknowledged RF packet, and
     * measured syslink P2P delivery under load is ~35% (2026-07-19 runs) —
     * at 2 Hz a 6 s window carries only 12 tries and can plausibly miss
     * entirely; at ~7 Hz it carries ~40 (miss probability ~0.65^40 ≈ 0).
     * BLE ignores the extra sends (they just refresh the adv payload the
     * controller is already re-broadcasting ~every 100 ms).  Boot-window
     * only, so the airtime cost is irrelevant. */
#define AUTO_ID_BEACON_MS 150u

    uint32_t own_nonce = hw_nonce();
    uint32_t peer_nonces[MAX_ELEMENTS];
    uint32_t peer_heard_ms[MAX_ELEMENTS];   /* window time of last beacon */
    bool     claimed[MAX_ELEMENTS];
    int      n_peers = 0;
    uint32_t beacon_accum_ms = AUTO_ID_BEACON_MS;    /* send on first cycle */

    /* A peer that finishes its own window inside ours is seen twice: first
     * by its nonce, then by the id it claimed (claimed frames carry no
     * nonce).  On BLE this is the common case, because the controller keeps
     * re-broadcasting a finished element's last discovery payload until its
     * first gossip frame replaces it.  Counting both ranked a late booter
     * one too high and over-counted n_total (hardware, 2026-11-07: id 4 of
     * 4 robots, stuck at the start barrier).  The switch from nonce to
     * claim is atomic at the sender, so a nonce not heard again after the
     * newest claim belongs to a claimant and is dropped; the window is
     * extended by AUTO_ID_CLAIM_SETTLE_MS after each new claim so live
     * co-booters have time to be heard again. */
    bool     any_claim    = false;
    uint32_t last_claim_ms = 0;

    memset(peer_nonces,   0, sizeof(peer_nonces));
    memset(peer_heard_ms, 0, sizeof(peer_heard_ms));
    memset(claimed,       0, sizeof(claimed));

    LOG_INF("auto_id: nonce=0x%08x  window=%u ms",
            own_nonce, CONFIG_TAPESTRY_AUTO_ID_WINDOW_MS);

    uint32_t beacons_sent = 0;
    uint32_t diag_accum_ms = 0;

    for (uint32_t elapsed = 0;
         elapsed < CONFIG_TAPESTRY_AUTO_ID_WINDOW_MS ||
         (any_claim && elapsed - last_claim_ms < AUTO_ID_CLAIM_SETTLE_MS &&
          elapsed < 2u * CONFIG_TAPESTRY_AUTO_ID_WINDOW_MS);
         elapsed += WM_CYCLE_MS) {

        /* Re-send the beacon each AUTO_ID_BEACON_MS (see the rationale at
         * the top of this function): one-shot media transmit a single
         * packet per send, so redundancy must come from repetition here. */
        beacon_accum_ms += WM_CYCLE_MS;
        if (beacon_accum_ms >= AUTO_ID_BEACON_MS) {
            gossip_send_discovery(own_nonce);
            beacons_sent++;
            beacon_accum_ms = 0;
        }

        /* Once-per-second progress line: a healthy two-element negotiation
         * shows nonces=1 within a second or two of window overlap.  Watching
         * this stay at 0 on both consoles while beacons_tx climbs is the
         * radio-blackout signature (see also the syslink p2p counter log). */
        diag_accum_ms += WM_CYCLE_MS;
        if (diag_accum_ms >= 1000u) {
            diag_accum_ms = 0;
            int n_running = 0;
            for (int i = 0; i < MAX_ELEMENTS; i++) {
                if (claimed[i]) { n_running++; }
            }
            LOG_INF("auto_id: t=%u ms  beacons_tx=%u  nonces_heard=%d  "
                    "ids_running=%d",
                    elapsed, beacons_sent, n_peers, n_running);
        }

        bool was_claimed[MAX_ELEMENTS];
        memcpy(was_claimed, claimed, sizeof(was_claimed));

        uint32_t batch[8];
        int got = gossip_drain_discovery(batch, ARRAY_SIZE(batch),
                                         claimed, MAX_ELEMENTS);
#ifdef CONFIG_BT
        /* The BLE scan callback pre-sorts frames into its own queues; the
         * generic drain above only sees what reaches the BLE rx queue
         * (claimed frames), so merge the BLE-side nonce queue too. */
        got += ble_transceiver_drain_nonces(batch + got,
                                            (int)ARRAY_SIZE(batch) - got);
        transport_drain_claimed(claimed, MAX_ELEMENTS);
#endif
        for (int i = 0; i < MAX_ELEMENTS; i++) {
            if (claimed[i] && !was_claimed[i]) {
                any_claim     = true;
                last_claim_ms = elapsed;
            }
        }
        for (int i = 0; i < got; i++) {
            if (batch[i] == own_nonce) {
                continue;   /* own echo — nRF RPA does not suppress self-rx */
            }
            bool dup = false;
            for (int j = 0; j < n_peers; j++) {
                if (peer_nonces[j] == batch[i]) {
                    peer_heard_ms[j] = elapsed;
                    dup = true;
                    break;
                }
            }
            if (!dup && n_peers < MAX_ELEMENTS) {
                peer_heard_ms[n_peers] = elapsed;
                peer_nonces[n_peers++] = batch[i];
            }
        }

        k_msleep(WM_CYCLE_MS);
    }

    /* Drop nonces last heard no later than the newest claim: their owners
     * have switched to a claimed id and are counted in claimed[].  (A nonce
     * heard in the same cycle as the claim is dropped too; a live
     * co-booter is heard again during the settle extension.) */
    if (any_claim) {
        int kept = 0;
        for (int i = 0; i < n_peers; i++) {
            if (peer_heard_ms[i] > last_claim_ms) {
                peer_nonces[kept]   = peer_nonces[i];
                peer_heard_ms[kept] = peer_heard_ms[i];
                kept++;
            }
        }
        if (kept != n_peers) {
            LOG_INF("auto_id: %d nonce(s) now claimed ids, not co-booting",
                    n_peers - kept);
        }
        n_peers = kept;
    }

    int n_running = 0;
    for (int i = 0; i < MAX_ELEMENTS; i++) {
        if (claimed[i]) { n_running++; }
    }

    int own_rank = 0;
    for (int i = 0; i < n_peers; i++) {
        if (peer_nonces[i] < own_nonce) { own_rank++; }
    }

    element_id_t id   = (element_id_t)own_rank;
    int          seen = 0;
    for (int i = 0; i < MAX_ELEMENTS; i++) {
        if (!claimed[i]) {
            if (seen == own_rank) { id = (element_id_t)i; break; }
            seen++;
        }
    }

    *n_total_out = n_peers + 1 + n_running;
    LOG_INF("auto_id: rank=%d co_booting=%d running=%d -> id=%u n_total=%d",
            own_rank, n_peers, n_running, (unsigned)id, *n_total_out);

    /* Retain the window's outcome: a console attached AFTER a console-less
     * boot can still learn what the (long gone) discovery window saw —
     * the application re-logs this via transport_get_negotiation_stats(). */
    s_neg.beacons_tx   = beacons_sent;
    s_neg.nonces_heard = (uint32_t)n_peers;
    s_neg.ids_running  = (uint32_t)n_running;
    return id;
}

void transport_get_negotiation_stats(uint32_t *beacons_tx,
                                     uint32_t *nonces_heard,
                                     uint32_t *ids_running)
{
    *beacons_tx   = s_neg.beacons_tx;
    *nonces_heard = s_neg.nonces_heard;
    *ids_running  = s_neg.ids_running;
}

/* ── Isolated-boot self-healing recovery ─────────────────────────────────── */
/*
 * See transport.h for the full contract.  Lifted from cf21bl-formation's
 * main.c (the only place this existed before) so element/cutebot — which
 * had NO recovery at all, staying isolated permanently until power-cycled —
 * gets it too, without a second copy to drift out of sync with the first.
 */
element_id_t transport_negotiate_id_retry(element_id_t isolated_id,
                                          int *n_total_out)
{
    element_state_t diag_state = {0};

    diag_state.id          = isolated_id;
    diag_state.orientation = orientation_identity();

    world_model_t diag_wm;
    wm_init(&diag_wm, isolated_id, &diag_state, 0.0f);

    uint32_t gossip_accum_ms = GOSSIP_INTERVAL_MS;   /* send immediately */
    uint32_t log_accum_ms    = 0;
    uint32_t reneg_in_ms     = 15000u + (k_cycle_get_32() % 30000u);

    for (;;) {
        transport_drain(&diag_wm, isolated_id);
        wm_tick(&diag_wm, WM_CYCLE_MS);
        wm_update_self(&diag_wm, &diag_state);

        /* Stationary elements are no part of the negotiated collective
         * (csm.h): hearing only one is still being alone. */
        int fresh = 0, active = 0;
        for (int i = 0; i < MAX_ELEMENTS; i++) {
            const wm_entry_t *e = &diag_wm.entries[i];
            if (e->is_active && !e->is_self && !element_is_stationary(e)) {
                active++;
                if (!e->is_stale) { fresh++; }
            }
        }

        if (fresh > 0) {
            /* A distinct-ID peer is visible — radio and identities are
             * fine; adopt the visible collective size. */
            *n_total_out = 1 + active;
            LOG_WRN("id=%u recovered: peer VISIBLE (fresh=%d) — n_total=%d",
                    (unsigned)isolated_id, fresh, *n_total_out);
            return isolated_id;
        }

        log_accum_ms += WM_CYCLE_MS;
        if (log_accum_ms >= 2000u) {
            log_accum_ms = 0;
            uint32_t btx, nonces, running;
            transport_get_negotiation_stats(&btx, &nonces, &running);
            uint32_t dup = gossip_own_id_frames();
            if (dup > 0u) {
                LOG_ERR("id=%u GROUNDED-DIAG: DUPLICATE ID — %u frames "
                        "from another element also claiming id=%u; "
                        "renegotiating in %u s",
                        (unsigned)isolated_id, dup,
                        (unsigned)isolated_id, reneg_in_ms / 1000u);
            } else {
                LOG_INF("id=%u GROUNDED-DIAG: peers fresh=0 active=%d "
                        "window(beacons=%u nonces=%u running=%u) "
                        "own_id_frames=0",
                        (unsigned)isolated_id, active, btx, nonces, running);
            }
        }

        gossip_accum_ms += WM_CYCLE_MS;
        if (gossip_accum_ms >= GOSSIP_INTERVAL_MS) {
            gossip_accum_ms = 0;
            diag_state.update_seq++;
            transport_send(&diag_state, TAPESTRY_QOS_SOFT_RT);
        }

        if (reneg_in_ms <= WM_CYCLE_MS) {
            LOG_INF("id=%u re-running auto-ID negotiation ...",
                    (unsigned)isolated_id);
            int nt;
            element_id_t nid = transport_negotiate_id(&nt);
            if (nt >= 2) {
                LOG_WRN("id=%u recovered via renegotiation: n_total=%d",
                        (unsigned)nid, nt);
                *n_total_out = nt;
                return nid;
            }
            /* Still isolated — same as the flight-validated original,
             * isolated_id/diag_state.id are deliberately NOT reassigned
             * to nid here even though negotiation just re-ran: keep
             * gossiping under the SAME identity across repeated failed
             * attempts rather than churning it every retry. */
            reneg_in_ms = 15000u + (k_cycle_get_32() % 30000u);
            LOG_INF("id=%u still alone after renegotiation — next retry "
                    "in %u s", (unsigned)isolated_id, reneg_in_ms / 1000u);
        } else {
            reneg_in_ms -= WM_CYCLE_MS;
        }

        k_msleep(WM_CYCLE_MS);
    }
}

/* ── Auto-ID lower-level primitives ─────────────────────────────────────── */

void transport_advertise_nonce(uint32_t nonce)
{
    /* Medium-agnostic: the discovery beacon is an ordinary gossip frame
     * (id=ELEMENT_ID_INVALID, nonce in update_seq), so tx via every
     * registered transceiver.  On BLE this lands in the advertising
     * payload, replicating the old ble_transceiver_advertise_nonce path. */
    gossip_send_discovery(nonce);
}

int transport_drain_nonces(uint32_t *out, int max)
{
#ifdef CONFIG_BT
    return ble_transceiver_drain_nonces(out, max);
#else
    ARG_UNUSED(out);
    ARG_UNUSED(max);
    return 0;
#endif
}

int transport_drain_claimed(bool *claimed_out, int max_id)
{
#ifdef CONFIG_BT
    return ble_transceiver_drain_claimed(claimed_out, max_id);
#else
    ARG_UNUSED(claimed_out);
    ARG_UNUSED(max_id);
    return 0;
#endif
}

/* ── transport_send_telemetry ────────────────────────────────────────────── */

#ifdef CONFIG_NETWORKING

void transport_send_telemetry(const world_model_t *wm, element_id_t element_id,
                              const scr_state_t *scr, uint32_t election_count)
{
    udp_transceiver_send_metric(wm, element_id);
    if (scr != NULL) {
        udp_transceiver_send_scr_metric(scr, election_count);
    }
}

#else /* BLE-only: emit serial CSV */

static void emit_serial_metric(element_id_t element_id,
                                const world_model_t *wm,
                                const scr_state_t   *scr,
                                uint32_t             election_count)
{
    const wm_consistency_metric_t *m = wm_get_metric(wm);

    float   age_sum = 0.0f;
    uint8_t age_cnt = 0;
    for (int i = 0; i < MAX_ELEMENTS; i++) {
        const wm_entry_t *e = &wm->entries[i];
        if (e->state.id == ELEMENT_ID_INVALID || e->is_self || !e->is_active) {
            continue;
        }
        age_sum += (float)e->age_ms;
        age_cnt++;
    }
    float mean_age = age_cnt > 0 ? age_sum / (float)age_cnt : 0.0f;

    uint8_t  quorum_state = 0;
    uint8_t  role         = 0;
    uint8_t  leader_id    = 0xFFu;

    if (scr != NULL) {
        quorum_state = (uint8_t)scr->quorum_state;
        role         = (uint8_t)scr->role;
        leader_id    = scr->leader_valid ? scr->leader_id : 0xFFu;
    }

    printk("METRIC,%u,%u,%.4f,%u,%u,%u,%u,%.1f\n",
           (unsigned)k_uptime_get_32(),
           (unsigned)element_id,
           (double)m->fresh_ratio,
           (unsigned)quorum_state,
           (unsigned)role,
           (unsigned)leader_id,
           (unsigned)election_count,
           (double)mean_age);
}

void transport_send_telemetry(const world_model_t *wm, element_id_t element_id,
                              const scr_state_t *scr, uint32_t election_count)
{
    serial_metric_accum_ms += WM_CYCLE_MS;
    if (serial_metric_accum_ms < GOSSIP_INTERVAL_MS) {
        return;
    }
    serial_metric_accum_ms = 0;
    emit_serial_metric(element_id, wm, scr, election_count);
}

#endif /* CONFIG_NETWORKING */
