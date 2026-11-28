/*
 * substrate_dotbot.h — Tapestry's substrate on a DotBot v3, over Inria's
 * DotBot-libs control core (drv/dotbot_control: wheel speed loops, the LH2 +
 * encoder pose estimator, the dashboard advertisement).
 *
 * The control core ticks every 10 ms from the platform background
 * (dotbot_platform.h), so the wheels stay under closed-loop control while
 * Tapestry's 100 ms loop computes or sleeps. substrate_move() turns a
 * normalized twist into per-wheel speed setpoints.
 *
 * Frames. DotBot-libs' estimator works in the LH2 site frame, mm: heading 0
 * faces +y, and it moves by (-sin, cos) of the heading, which grows with
 * (left - right) wheel travel, i.e. on a right turn seen from above. That
 * frame is mirrored against Tapestry's, where (as on the Cutebots) heading 0
 * faces +x and grows counter-clockwise toward +y, a LEFT turn. So y flips:
 *   x_units = (x_mm - DOTBOT_FIELD_X0_MM) / DOTBOT_MM_PER_UNIT
 *   y_units = (DOTBOT_FIELD_Y0_MM - y_mm) / DOTBOT_MM_PER_UNIT
 *   heading = -heading_inria - 90 deg
 * and a positive Tapestry turn rate drives the right wheel faster. Without
 * the flip a lone DotBot is self-consistent, but next to Cutebots it turned
 * right where they turned left (mixed-fleet run, 2026-11-16).
 */

#ifndef TAPESTRY_SUBSTRATE_DOTBOT_H
#define TAPESTRY_SUBSTRATE_DOTBOT_H

#include <stdbool.h>
#include <stdint.h>

#include <tapestry/substrate.h>

#include "geometry.h"   /* DotBot-libs: DB_TRACK_EFFECTIVE */

/* Field mapping; the defaults suit `dotbot config init --field 2m`. The
 * element's CMake sets DOTBOT_MM_PER_UNIT from DOTBOT_FIELD_MM. Y0 is the
 * site y of Tapestry's y = 0, the field's far edge since y flips. */
#ifndef DOTBOT_FIELD_X0_MM
#define DOTBOT_FIELD_X0_MM   0.0f
#endif
#ifndef DOTBOT_FIELD_Y0_MM
#define DOTBOT_FIELD_Y0_MM   (100.0f * DOTBOT_MM_PER_UNIT)
#endif
#ifndef DOTBOT_MM_PER_UNIT
#define DOTBOT_MM_PER_UNIT   20.0f      /* 2000 mm field = WORLD_SIZE 100 */
#endif

/* What substrate_move()'s normalized 1.0 means. Inria's guide caps waypoint
 * driving near people at 300 mm/s. */
#ifndef DOTBOT_V_MAX_MM_S
#define DOTBOT_V_MAX_MM_S    300.0f
#endif
#ifndef DOTBOT_W_MAX_RAD_S
#define DOTBOT_W_MAX_RAD_S   6.0f
#endif
/* Wheel track used to split a turn rate into wheel speeds: the one Inria's
 * odometry divides by (DotBot-libs geometry.h, 81 mm on v3). */
#ifndef DOTBOT_TRACK_MM
#define DOTBOT_TRACK_MM      DB_TRACK_EFFECTIVE
#endif
/* Odometry scale default (see dotbot_substrate_set_odom_scale()). */
#ifndef DOTBOT_ODOM_SCALE
#define DOTBOT_ODOM_SCALE    1.0f
#endif

/* Heading acquisition: spin in place, as the steering's NO_HEADING turn does
 * (steering.h): wheels at +/- this speed, at least one full turn
 * (2 pi x 41 mm / 200 mm/s = 1.29 s), which leaves the heading within about a
 * degree rather than the ~4 at the moment it first locks. */
#ifndef DOTBOT_ACQUIRE_SPIN_MM_S
#define DOTBOT_ACQUIRE_SPIN_MM_S 200
#endif
#ifndef DOTBOT_ACQUIRE_TURN_MS
#define DOTBOT_ACQUIRE_TURN_MS   1300u
#endif

/* Off the floor: a robot picked up stops seeing the base station, so no LH2
 * fix newer than this means "lifted, or out of view": the wheels stop.
 * Fixes arrive at 10 Hz. */
#ifndef DOTBOT_FIX_STALE_MS
#define DOTBOT_FIX_STALE_MS      300u
#endif
/* ... and fixes must have been arriving this long before the heading spin
 * turns the wheels, so a robot being set down doesn't spin in the hand. */
#ifndef DOTBOT_ACQUIRE_SETTLE_MS
#define DOTBOT_ACQUIRE_SETTLE_MS 500u
#endif

typedef struct {
    float   x, y;          /* logical units */
    float   heading;       /* radians, Tapestry convention */
    bool    tracking;      /* estimator TRACKING: pose and heading valid */
    uint8_t estimator;     /* db_pose_estimator_status_t */
    uint16_t battery_mv;
} dotbot_pose_t;

/* Latest pose, as Tapestry sees it. */
void dotbot_substrate_pose(dotbot_pose_t *out);

/* LH2 pipeline counters, for finding where fixes stop: SPIM4 interrupts
 * handed to SwarmIT, keep-alive calls (which run the solve), and new fixes
 * (solve sequence advanced), with the last fix and its age. */
typedef struct {
    uint32_t isr;
    uint32_t keepalive;
    uint32_t fixes;
    uint32_t fix_x, fix_y;   /* site frame, mm */
    uint32_t fix_age_ms;     /* since the last new fix; UINT32_MAX before one */
} dotbot_lh2_stats_t;
void dotbot_substrate_lh2_stats(dotbot_lh2_stats_t *out);
/* Call from SPIM4_IRQHandler (counts, then swarmit_localization_handle_isr()). */
void dotbot_substrate_lh2_isr(void);

/*
 * Spin in place until the estimator tracks (heading acquired) and at least
 * one full turn is done, or until timeout_ms. The LH2 photodiode sits
 * DB_LH2_LEVER_ARM (51.5 mm) ahead of the axle, so a spin sweeps it round a
 * circle the estimator's seed chain can solve for heading (pose_estimator.c
 * _chain_add). The status LED must stay dim and single-channel meanwhile
 * (substrate_set_signal()). The robot ends where it started.
 * The wheels turn only while LH2 fixes have been arriving for
 * DOTBOT_ACQUIRE_SETTLE_MS: a robot held in the hand stays still.
 * Blocks (the background keeps running). Returns true once tracking.
 */
bool dotbot_substrate_acquire_heading(uint32_t timeout_ms);

/* True while the newest LH2 fix is younger than DOTBOT_FIX_STALE_MS. */
bool dotbot_substrate_fix_fresh(void);

/*
 * How far, in mm, the estimator's idea of where the photodiode is lies from
 * the newest LH2 fix, or a negative value when there is no fresh fix or the
 * estimator isn't tracking. A few tens of mm normally; hundreds means the
 * estimate has run away from the fixes while still claiming to track.
 */
float dotbot_substrate_fix_gap_mm(void);

/* Forget the pose: the estimator starts over seeding from fixes, and the
 * heading must be acquired again. */
void dotbot_substrate_reseed(void);

/*
 * Dead reckoning, no LH2: set the pose outright (logical units, Tapestry
 * heading). DotBot-libs' estimator then integrates the wheel encoders; without
 * fixes it reports LOST after a timeout but keeps integrating, so
 * dotbot_substrate_pose() stays a valid dead-reckoned estimate.
 */
void dotbot_substrate_seed(float x, float y, float heading);

/*
 * Odometry scale for this robot: wheel encoder counts are multiplied by it
 * before Inria's control core sees them (pose estimate and wheel speed loop
 * alike), so a robot whose counts cover more floor than DotBot-libs'
 * DB_MM_PER_COUNT assumes (wheel size, gearing) measures true distance.
 * Calibrate with examples/element/dotbot/bench.choreo.toml: real travel /
 * estimated travel. Default DOTBOT_ODOM_SCALE; set once at boot, per robot.
 */
void dotbot_substrate_set_odom_scale(float scale);

#endif /* TAPESTRY_SUBSTRATE_DOTBOT_H */
