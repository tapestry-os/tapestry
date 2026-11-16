/*
 * ground_config.h — Cutebot tuning for the shared ground core
 * (examples/element/ground/ground.h lists every macro this must define).
 *
 * The values are the Cutebot's own formation.h constants; their comments
 * there record how each was tuned on hardware. The force -> twist constants
 * below are in Cutebot motor percent, the unit cutebot.c's substrate takes.
 */

#ifndef TAPESTRY_CUTEBOT_GROUND_CONFIG_H
#define TAPESTRY_CUTEBOT_GROUND_CONFIG_H

#include <zephyr/logging/log.h>

#include "formation.h"

/* ── Tracking ────────────────────────────────────────────────────────────── */

#define GROUND_TRACK_MAX_FORCE        DEMO_TRACK_MAX_FORCE
#define GROUND_TRACK_SLOW_RADIUS      DEMO_TRACK_SLOW_RADIUS
#define GROUND_TRACK_ARRIVE_EPS       DEMO_TRACK_ARRIVE_EPS
#define GROUND_TRACK_MIN_SEP          DEMO_TRACK_MIN_SEP
#define GROUND_TRACK_EMERGENCY_K      DEMO_TRACK_EMERGENCY_K
#define GROUND_TRACK_STATIONARY_SEP   DEMO_TRACK_STATIONARY_SEP
#define GROUND_TRACK_STATIONARY_K     DEMO_TRACK_STATIONARY_K
#define GROUND_TRACK_REPEL_DEADBAND   DEMO_TRACK_REPEL_DEADBAND
#define GROUND_FENCE_MARGIN           DEMO_ARENA_FENCE_MARGIN

/* |cos(bearing error)| below which ground_force_to_twist() stops blending
 * forward+turn and rotates in place instead — see that function's doc
 * for why. 0.5 brackets bearing errors of 60-120 degrees, the region
 * close enough to the true 90-degree singularity that cos's derivative
 * (hence its sensitivity to heading noise) is near its own maximum.
 * Deliberately NOT a blanket "beyond 60 degrees" gate: bearing errors
 * near 180 degrees are the opposite case (cos near ITS extremum, so
 * near-zero sensitivity to noise) and must keep reversing straight
 * toward the target instead — see test_track_reverses_when_exactly_
 * behind (exactly 180, well outside this band). A turn that starts
 * inside the band (e.g. the ~105-degree re-form case) still converges:
 * it rotates in place until the remaining error exits the band, then
 * resumes the normal blend — see those tests' results, not just their
 * starting angle. */
#define GROUND_TRACK_ROTATE_IN_PLACE_COS_MAX  0.5f

/* ── Force -> twist (Cutebot motor percent) ──────────────────────────────── */

/* Maps resultant force magnitude to motor speed percent. */
#define GROUND_FORCE_TO_SPEED  0.6f

/* Steering gain: scales lateral force to differential turn. */
#define GROUND_TURN_GAIN       12.0f
#define GROUND_TURN_SPACING    DEMO_TARGET_SPACING

/* Minimum motor % that overcomes stiction (measured). Any non-zero
 * speed command is snapped up to this so the motors actually turn. */
#define GROUND_MIN_STICTION    22

/* Speed and turn clamps, motor %; the command is percent / 100. */
#define GROUND_TWIST_MAX_SPEED 22.0f
#define GROUND_TWIST_MAX_TURN  15.0f
#define GROUND_TWIST_SCALE     100.0f

/* ── Discovery ───────────────────────────────────────────────────────────── */

#define GROUND_DISCOVERY_CONFIRM_POLLS     DEMO_DISCOVERY_CONFIRM_POLLS
#define GROUND_DISCOVERY_BACKUP_HOLDOFF_MS DEMO_DISCOVERY_BACKUP_HOLDOFF_MS
#define GROUND_DISCOVERY_MIN_SPEED         DEMO_DISCOVERY_MIN_SPEED
/* The checkered play area: the whole border ring is drift margin. */
#define GROUND_SAFE_ZONE_MARGIN            DEMO_SQUARE_UNITS

/* ── Logging: same "formation" log module as before the move ─────────────── */

#define GROUND_LOG_MODULE()   LOG_MODULE_DECLARE(formation, LOG_LEVEL_DBG)
#define GROUND_LOG_DBG(...)   LOG_DBG(__VA_ARGS__)
#define GROUND_LOG_INF(...)   LOG_INF(__VA_ARGS__)

#endif /* TAPESTRY_CUTEBOT_GROUND_CONFIG_H */
