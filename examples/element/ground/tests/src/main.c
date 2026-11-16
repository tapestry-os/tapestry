/*
 * Unit tests for examples/element/ground/ground_element.c — the Choreo
 * runtime loop shared by wheeled ground elements — running the real
 * L4 (world model, facts), L5 (SCR) and L6/L7 (BSE, Choreo) code with the
 * leak script compiled in, and a stub transport (transport_stub.c).
 *
 * One element (id 0 of 4) is driven tick by tick; its three peers exist only
 * as gossip frames the test queues. The pose is held still: these tests are
 * about the loop's decisions, not motion (ground_track_target's law has its
 * own tests in element/cutebot/tests).
 */

#include <math.h>
#include <string.h>
#include <zephyr/ztest.h>

#include <tapestry/choreo.h>
#include <tapestry/csm.h>
#include <tapestry/scr.h>
#include <tapestry/wire.h>

#include "choreo_script.h"
#include "ground_element.h"
#include "transport_stub.h"

unsigned test_evt_count;

static ground_element_t g;

#define SELF_ID   0
#define N_TOTAL   4
#define SETTLE_STEPS (800u / WM_CYCLE_MS)    /* ground_element.c's barrier */

static const ground_pose_t k_start = { 60.0f, 50.0f, 0.0f };
static const float peer_x[N_TOTAL] = { 0.0f, 50.0f, 40.0f, 50.0f };
static const float peer_y[N_TOTAL] = { 0.0f, 60.0f, 50.0f, 40.0f };

/* The leak script's steps, found from its structure rather than hard-coded
 * indices: every search leg jumps to "found" on landmark_added; "ring"
 * follows it. */
static unsigned step_found(void) { return k_choreo_script[0].on[0].goto_step_idx; }
static unsigned step_ring(void)  { return step_found() + 1u; }

static void queue_peers(int n_robots, bool third_is_stationary)
{
    for (element_id_t id = 1; id <= (element_id_t)n_robots; id++) {
        uint16_t flags = (third_is_stationary && id == 3) ? ELEMENT_HEALTH_STATIONARY : 0;
        stub_queue_peer(id, peer_x[id], peer_y[id], flags);
    }
}

static void boot(void)
{
    stub_reset(SELF_ID, N_TOTAL);
    test_evt_count = 0;
    ground_element_negotiate(&g);
    zassert_equal(ground_element_start(&g, &k_start), 0, "leak script rejected");
}

/* Barrier steps with all three robot peers gossiping; returns the step on
 * which it released, or 0 if it never did within max_steps. */
static unsigned run_barrier(unsigned max_steps)
{
    for (unsigned step = 1; step <= max_steps; step++) {
        queue_peers(3, false);
        if (ground_element_barrier_step(&g)) {
            return step;
        }
    }
    return 0;
}

/* One main-loop iteration as a platform makes it. `last_speed` stands in for
 * the command the robot was executing (the discovery motion gate reads it);
 * pass NAN to keep the loop's own previous command. */
static void tick(bool peers, const ground_pose_t *pose, bool on_target,
                 float last_speed, ground_cmd_t *cmd)
{
    if (peers) {
        queue_peers(3, false);
    }
    ground_element_tick_begin(&g);
    if (!isnan(last_speed)) {
        g.speed_cmd = last_speed;
    }
    ground_sense_t sense = { .pose = *pose, .target_level = on_target,
                             .target_seen = on_target };
    ground_element_tick(&g, &sense, cmd);
    ground_element_gossip(&g);
}

/* ── Boot ─────────────────────────────────────────────────────────────────── */

ZTEST(ground_element, test_negotiate_takes_auto_id_result)
{
    boot();
    zassert_equal(g.id, SELF_ID);
    zassert_equal(g.n_total, N_TOTAL);
    zassert_equal(stub.retry_calls, 0u, "peers were heard: no retry");
    zassert_equal(stub.sends[TAPESTRY_QOS_SOFT_RT], 1u, "start announces the seed once");
    zassert_within(stub.last_sent.position.x, k_start.x, 1e-6f);
    zassert_within(stub.last_sent.position.y, k_start.y, 1e-6f);
}

ZTEST(ground_element, test_isolated_boot_renegotiates)
{
    stub_reset(SELF_ID, 1);            /* auto-ID heard nobody */
    stub.n_total_after_retry = N_TOTAL;
    ground_element_negotiate(&g);
    zassert_equal(stub.retry_calls, 1u);
    zassert_equal(g.n_total, N_TOTAL, "n_total comes from the retry");
}

/* ── Start barrier ────────────────────────────────────────────────────────── */

ZTEST(ground_element, test_barrier_releases_after_settle_time)
{
    boot();
    zassert_equal(run_barrier(100), SETTLE_STEPS,
                  "releases after exactly 800 ms of all peers fresh");
}

ZTEST(ground_element, test_barrier_holds_without_peers)
{
    boot();
    for (int step = 0; step < 100; step++) {
        zassert_false(ground_element_barrier_step(&g), "released alone at step %d", step);
    }
}

ZTEST(ground_element, test_barrier_does_not_count_a_stationary_peer)
{
    boot();
    for (int step = 0; step < 100; step++) {
        queue_peers(3, true);   /* two robots + a sensor post */
        zassert_false(ground_element_barrier_step(&g),
                      "released one robot early at step %d", step);
    }
}

ZTEST(ground_element, test_barrier_gossips_own_state)
{
    boot();
    unsigned before = stub.sends[TAPESTRY_QOS_SOFT_RT];
    for (int step = 0; step < 10; step++) {
        ground_element_barrier_step(&g);
    }
    /* First step sends at once (accumulator primed), then every 500 ms. */
    zassert_equal(stub.sends[TAPESTRY_QOS_SOFT_RT] - before, 2u);
}

/* ── Discovery -> TARGET fact -> stop -> ring ─────────────────────────────── */

ZTEST(ground_element, test_find_is_published_once_synced_then_robot_rings_it)
{
    ground_cmd_t cmd;
    boot();
    zassert_true(run_barrier(100) > 0);

    /* The search runs once quorum is up (GROUND_QUORUM_UP_MS after boot);
     * until then the script is suspended and takes no transitions. */
    for (int i = 0; i < 40 && !g.quorum_up; i++) {
        tick(true, &k_start, false, NAN, &cmd);
    }
    zassert_true(g.quorum_up);

    /* Driving forward over the marker: confirmed on the second dark poll. */
    tick(true, &k_start, true, 0.5f, &cmd);
    zassert_false(g.discovery.discovered, "one poll must not confirm");
    tick(true, &k_start, true, 0.5f, &cmd);
    zassert_true(g.discovery.discovered);
    zassert_true(g.own_state.discovered, "gossiped bit set");
    zassert_true(cmd.speed == 0.0f && cmd.rate == 0.0f, "finder stops where it stands");

    /* Not yet synced with any peer's fact table (and well under
     * FACT_SYNC_TIMEOUT_MS since boot): the publish is held and retried. */
    zassert_true(g.target_pending);
    zassert_false(g.target_valid);
    for (int i = 0; i < 5; i++) {
        tick(true, &k_start, false, NAN, &cmd);
        zassert_true(cmd.speed == 0.0f && cmd.rate == 0.0f, "still stopped");
    }
    zassert_true(g.target_pending, "still waiting for sync");

    /* A peer's fact digest arrives: the next tick publishes. */
    wm_fact_heard_digest(&g.wm, 0x1234u);
    tick(true, &k_start, false, NAN, &cmd);
    zassert_false(g.target_pending);
    zassert_true(g.target_valid, "TARGET fact held");
    zassert_within(g.target.pos.x, k_start.x, 1e-4f);
    zassert_within(g.target.pos.y, k_start.y, 1e-4f);

    /* landmark_added moves the script to "found" (a HOLD) ... */
    unsigned found = step_found();
    zassert_equal(k_choreo_script[found].goal.type, CHOREO_GOAL_HOLD);
    for (int i = 0; i < 5 && choreo_script_step() != (int)found; i++) {
        tick(true, &k_start, false, NAN, &cmd);
    }
    zassert_equal(choreo_script_step(), (int)found);

    /* ... and after its 4 s, "ring": a FORM around the published point. The
     * finder stands at the ring's centre, so its vertex is a radius away and
     * it must now move — the stop-on-discovery has been released. */
    unsigned ring = step_ring();
    zassert_equal(k_choreo_script[ring].goal.type, CHOREO_GOAL_FORM);
    for (int i = 0; i < 80 && choreo_script_step() != (int)ring; i++) {
        tick(true, &k_start, false, NAN, &cmd);
    }
    zassert_equal(choreo_script_step(), (int)ring, "found's hold elapsed");
    tick(true, &k_start, false, NAN, &cmd);
    tick(true, &k_start, false, NAN, &cmd);
    zassert_equal(g.dir->type, TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT);
    float d = hypotf(g.dir->target.x - k_start.x, g.dir->target.y - k_start.y);
    zassert_within(d, k_choreo_script[ring].goal.radius, 0.5f,
                   "ring vertex is a radius from the published point (got %f)", (double)d);
    zassert_true(cmd.speed != 0.0f || cmd.rate != 0.0f, "finder rejoins the ring");
}

ZTEST(ground_element, test_known_target_suppresses_own_hits)
{
    ground_cmd_t cmd;
    boot();
    zassert_true(run_barrier(100) > 0);

    /* Someone already published the leak elsewhere. */
    wm_fact_heard_digest(&g.wm, 0x1234u);
    position_t elsewhere = { 30.0f, 30.0f, 0.0f };
    fact_key_t key;
    zassert_equal(wm_fact_publish(&g.wm, FACT_TYPE_TARGET, &elsewhere, 0u,
                                  FACT_IMMUTABLE | FACT_PRIO(3), &key),
                  WM_FACT_CREATED);

    for (int i = 0; i < 10; i++) {
        tick(true, &k_start, true, 0.5f, &cmd);
    }
    zassert_false(g.discovery.discovered, "single finder: own hits ignored");
    zassert_false(g.own_state.discovered);
}

ZTEST(ground_element, test_no_find_while_reversing_or_outside_safe_zone)
{
    ground_cmd_t cmd;
    boot();
    zassert_true(run_barrier(100) > 0);

    for (int i = 0; i < 10; i++) {
        tick(true, &k_start, true, -0.5f, &cmd);    /* backing up */
    }
    zassert_false(g.discovery.discovered, "reversing must not discover");

    const ground_pose_t border = { 5.0f, 50.0f, 0.0f };   /* in the border ring */
    for (int i = 0; i < 10; i++) {
        tick(true, &border, true, 0.5f, &cmd);
    }
    zassert_false(g.discovery.discovered, "outside the safe zone must not discover");
}

/* ── Quorum ───────────────────────────────────────────────────────────────── */

ZTEST(ground_element, test_quorum_loss_sends_hard_rt_once_and_freezes_form)
{
    ground_cmd_t cmd;
    boot();
    zassert_true(run_barrier(100) > 0);

    /* Quorum comes up only after GROUND_QUORUM_UP_MS (2 s) of sustained
     * peers, counted from boot. */
    for (int i = 0; i < 30; i++) {
        tick(true, &k_start, false, NAN, &cmd);
    }
    zassert_true(g.quorum_up);
    zassert_equal(stub.sends[TAPESTRY_QOS_HARD_RT], 0u);

    /* Every peer falls silent: they go stale, quorum is lost. */
    for (int i = 0; i < 80; i++) {
        tick(false, &k_start, false, NAN, &cmd);
    }
    zassert_false(g.quorum_up);
    zassert_equal(stub.sends[TAPESTRY_QOS_HARD_RT], 1u, "one HARD_RT per outage");
    zassert_equal(choreo_current_goal_type(), CHOREO_GOAL_FORM, "still searching");
    zassert_true(cmd.speed == 0.0f && cmd.rate == 0.0f,
                 "peer-referential FORM freezes without quorum");
}

ZTEST_SUITE(ground_element, NULL, NULL, NULL, NULL, NULL);
