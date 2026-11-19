/*
 * main.c — Tapestry element on a DotBot v3 (SwarmIT sandbox image).
 *
 * The Choreo runtime is the shared ground-element loop
 * (examples/element/ground/ground_element.h); this file supplies the DotBot
 * parts:
 *
 *   pose     Inria's LH2 + encoder estimator (substrate_dotbot.h), a real
 *            absolute position in the LH2 field. Before anything else the
 *            robot turns in place until the estimator tracks (heading
 *            acquired), and again whenever tracking is lost mid-run.
 *            With DOTBOT_DEAD_RECKONING (no LH2): placed by hand at the
 *            Cutebots' start pose for its id, then wheel encoders only.
 *   leak     learned from peers as a shared TARGET fact. With
 *            DOTBOT_VIRTUAL_LEAK, also a pretend sensor: a disc in the field
 *            (DOTBOT_LEAK_X/Y/R, logical units) that "reads dark" while the
 *            robot is over it.
 *   radio    Tapestry gossip over Mari through the host relay
 *            (transceiver_mari.h); the Inria advertisement keeps the PyDotBot
 *            dashboard showing the robot.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include <tapestry/choreo.h>
#include <tapestry/csm.h>
#include <tapestry/substrate.h>
#include <tapestry/transport.h>

#include "dotbot_platform.h"
#include "ground_element.h"
#include "odom_calibration.h"
#include "ground_config.h"
#include "substrate_dotbot.h"
#include "swarmit.h"
#include "transceiver_mari.h"

#include <zephyr/kernel.h>

/* The virtual leak: centre and radius in logical units. The default sits
 * where leak.choreo.toml's search spiral covers well (15-35 units from the
 * centre), a 120 mm disc like the Cutebots' printed marker. */
#ifndef DOTBOT_LEAK_X
#define DOTBOT_LEAK_X 70.0f
#endif
#ifndef DOTBOT_LEAK_Y
#define DOTBOT_LEAK_Y 70.0f
#endif
#ifndef DOTBOT_LEAK_R
#define DOTBOT_LEAK_R DOTBOT_MM(60)
#endif

/* Dead reckoning: start one step out from the field centre along the
 * robot's own outward heading, ids round the circle — the Cutebots'
 * compute_start_pos(), so the same placement table applies. */
#ifndef DOTBOT_START_RADIUS
#define DOTBOT_START_RADIUS 10.0f
#endif

/* Position trace in the event log, every this many ms (0 = off). */
#ifndef DOTBOT_TRACE_MS
#define DOTBOT_TRACE_MS 2000u
#endif

/* Heading acquisition: per attempt, and how long tracking may be lost
 * before the robot stops and re-acquires. */
#define ACQUIRE_TIMEOUT_MS   20000u
#define ACQUIRE_ATTEMPTS     3
#define TRACKING_GRACE_MS     1000u

static ground_element_t g;

/* ── interrupts: the bootloader routes these to the sandbox ──────────────── */

static void on_radio_rx(const uint8_t *data, size_t length)
{
    /* Tapestry frames from the relay; everything else (dashboard commands)
     * is ignored: Tapestry drives the motors. */
    (void)transceiver_mari_rx_payload(data, length);
}

void IPC_IRQHandler(void)
{
    swarmit_ipc_isr(on_radio_rx);
}

void SPIM4_IRQHandler(void)
{
    dotbot_substrate_lh2_isr();
}

/* ── helpers ─────────────────────────────────────────────────────────────── */

static __attribute__((unused)) bool in_leak_zone(float x, float y)
{
    float dx = x - DOTBOT_LEAK_X;
    float dy = y - DOTBOT_LEAK_Y;
    return dx * dx + dy * dy <= DOTBOT_LEAK_R * DOTBOT_LEAK_R;
}

static __attribute__((unused)) void start_pose(element_id_t id, int n_total, ground_pose_t *pose)
{
    float a = 2.0f * (float)M_PI * (float)id / (float)(n_total > 1 ? n_total : 1);
    pose->x       = 50.0f + DOTBOT_START_RADIUS * cosf(a);
    pose->y       = 50.0f + DOTBOT_START_RADIUS * sinf(a);
    pose->heading = a;
}

/* The LH2 pipeline's counters and the estimator, on one log line. */
static __attribute__((unused)) void log_lh2(const char *when)
{
    dotbot_lh2_stats_t st;
    dotbot_pose_t p;
    dotbot_substrate_lh2_stats(&st);
    dotbot_substrate_pose(&p);
    GROUND_EVT(INF, "lh2 %s: isr=%u ka=%u fixes=%u last=(%u,%u) %ums ago est=%u",
               when, (unsigned)st.isr, (unsigned)st.keepalive, (unsigned)st.fixes,
               (unsigned)st.fix_x, (unsigned)st.fix_y, (unsigned)st.fix_age_ms,
               (unsigned)p.estimator);
}

static __attribute__((unused)) void acquire_heading_or_wait(void)
{
    for (int attempt = 1; !dotbot_substrate_acquire_heading(ACQUIRE_TIMEOUT_MS); attempt++) {
        /* No fixes: LH2 uncalibrated, no base station in view, or lifted. */
        substrate_set_signal(SUBSTRATE_SIGNAL_FAILED);
        log_lh2("not acquired");
        if (attempt >= ACQUIRE_ATTEMPTS) {
            /* Driving on would only wander: stand still, red, until
             * restarted. */
            GROUND_EVT(ERR, "heading not acquired after %d attempts — stopped",
                       attempt);
            for (;;) {
                k_msleep(10000);
                log_lh2("stopped");
            }
        }
        k_msleep(3000);
    }
    log_lh2("acquired");
}

/* ── main ────────────────────────────────────────────────────────────────── */

int main(void)
{
    dotbot_platform_init();
    substrate_init();
    substrate_set_signal(SUBSTRATE_SIGNAL_IDLE);

    /* Odometry scale for dead reckoning only: on LH2, the pose estimator is
     * tuned for raw counts and the fixes correct the position. */
#ifdef DOTBOT_DEAD_RECKONING
    const dotbot_odom_cal_t *cal = dotbot_odom_cal_lookup(swarmit_read_device_id());
    if (cal != NULL) {
        dotbot_substrate_set_odom_scale(cal->odom_scale);
    }
#endif

    dotbot_pose_t p;
#ifndef DOTBOT_DEAD_RECKONING
    acquire_heading_or_wait();
    dotbot_substrate_pose(&p);
    GROUND_EVT(INF, "heading acquired at (%.1f,%.1f) %.0f deg",
               (double)p.x, (double)p.y, (double)(p.heading * 57.2958f));
#endif

    if (transport_init() != 0) {
        GROUND_EVT(ERR, "transport init failed — no peer awareness");
    }
    ground_element_negotiate(&g);   /* ends with the id blink: place the robot now */
#ifndef DOTBOT_DEAD_RECKONING
    log_lh2("after auto-ID");
#endif

#ifdef DOTBOT_DEAD_RECKONING
    /* Placed by hand at the start pose for its id; encoders from here. */
    ground_pose_t start;
    start_pose(g.id, g.n_total, &start);
    dotbot_substrate_seed(start.x, start.y, start.heading);
    GROUND_EVT(INF, "id=%u dead reckoning from (%.1f,%.1f) %.0f deg, odom x%.3f%s",
               (unsigned)g.id, (double)start.x, (double)start.y,
               (double)(start.heading * 57.2958f),
               (double)(cal ? cal->odom_scale : DOTBOT_ODOM_SCALE),
               cal ? "" : " (default)");
#else
    /* The start pose is where the robot really is: LH2 is absolute. */
    dotbot_substrate_pose(&p);
    ground_pose_t start = { p.x, p.y, p.heading };
#endif
    if (ground_element_start(&g, &start) != 0) {
        for (;;) {
            k_msleep(1000);     /* script rejected: stay put, keep the watchdog fed */
        }
    }

    while (!ground_element_barrier_step(&g)) {
        k_msleep(WM_CYCLE_MS);
    }
#ifndef DOTBOT_DEAD_RECKONING
    log_lh2("start");
#endif

    uint32_t untracked_ms = 0;
    for (;;) {
        ground_element_tick_begin(&g);

        dotbot_substrate_pose(&p);
#ifdef DOTBOT_DEAD_RECKONING
        p.tracking = true;      /* the encoder estimate is all there is */
#endif
        if (!p.tracking) {
            untracked_ms += WM_CYCLE_MS;
            if (untracked_ms >= TRACKING_GRACE_MS) {
                /* Lifted, moved by hand, or out of view: stop, find the
                 * heading again, then carry on. Peers see this robot go
                 * stale meanwhile, as if it had left. */
                substrate_twist_t stop = { 0 };
                substrate_move(&stop);
                GROUND_EVT(WRN, "id=%u tracking lost — re-acquiring heading",
                           (unsigned)g.id);
                acquire_heading_or_wait();
                untracked_ms = 0;
                dotbot_substrate_pose(&p);
            }
        } else {
            untracked_ms = 0;
        }

#ifdef DOTBOT_VIRTUAL_LEAK
        bool on_leak = p.tracking && in_leak_zone(p.x, p.y);
#else
        bool on_leak = false;   /* no sensor: the leak arrives as a peer's fact */
#endif
        ground_sense_t sense = {
            .pose         = { p.x, p.y, p.heading },
            .target_level = on_leak,
            .target_seen  = on_leak,
        };
        ground_cmd_t cmd;
        ground_element_tick(&g, &sense, &cmd);

        substrate_twist_t twist = { 0 };
        if (p.tracking) {
            twist.linear.x  = cmd.speed;
            twist.angular.z = cmd.rate;
        }
        substrate_move(&twist);
        ground_set_leds(&g.wm, cmd.indicator);
        ground_element_gossip(&g);

#if DOTBOT_TRACE_MS > 0
        /* Where it thinks it is, where it is going, and what it commands. */
        static uint32_t trace_ms;
        trace_ms += WM_CYCLE_MS;
        if (trace_ms >= DOTBOT_TRACE_MS) {
            trace_ms = 0;
            bool moving = g.dir->type == TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT;
            GROUND_EVT(INF, "id=%u s%d est=(%.1f,%.1f,%.0f) tgt=(%.1f,%.1f)%s spd=%.2f rate=%.2f",
                       (unsigned)g.id, choreo_script_step(),
                       (double)p.x, (double)p.y, (double)(p.heading * 57.2958f),
                       (double)(moving ? g.dir->target.x : 0.0f),
                       (double)(moving ? g.dir->target.y : 0.0f),
                       moving ? "" : "-", (double)cmd.speed, (double)cmd.rate);
#ifndef DOTBOT_DEAD_RECKONING
            log_lh2("run");
#endif
        }
#endif

        k_msleep(WM_CYCLE_MS);
    }
}
