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

/* ── Element loop (ground_element.h) ─────────────────────────────────────── */

/* quorum_min/quorum_target from Kconfig (default 1/1): the scripts only ever
 * need one fresh peer, same threshold cf21bl-formation and webots-formation
 * use. */
#define GROUND_QUORUM_MIN      CONFIG_TAPESTRY_QUORUM_MIN
#define GROUND_QUORUM_TARGET   CONFIG_TAPESTRY_QUORUM_TARGET
/* SCR_CAP_ACTUATOR satisfies CHOREO_CAP_LOCOMOTION; SCR_CAP_ABS_POSITION
 * satisfies FORM's frame=absolute — honestly but weakly: the Cutebot's
 * "absolute position" is dead reckoning from compute_start_pos()'s shared
 * seed formula (main.c), and drifts over a long mission. */
#define GROUND_SCR_CAPS        (SCR_CAP_ACTUATOR | SCR_CAP_ABS_POSITION)
/* FORM slots stay on the checkered play area. */
#define GROUND_FORM_BOUNDS_MARGIN DEMO_SQUARE_UNITS
/* CONFIG_I2C is this app's proxy for "building for the physical Cutebot",
 * whose line sensors detect the leak/spill target. */
#ifdef CONFIG_I2C
#define GROUND_HAS_TARGET_SENSOR 1
#endif

/* ── Logging: the same log modules as before the move ────────────────────── */

#define GROUND_LOG_MODULE()         LOG_MODULE_DECLARE(formation, LOG_LEVEL_DBG)
#define GROUND_ELEMENT_LOG_MODULE() LOG_MODULE_DECLARE(demo, LOG_LEVEL_INF)
#define GROUND_LOG_DBG(...)   LOG_DBG(__VA_ARGS__)
#define GROUND_LOG_INF(...)   LOG_INF(__VA_ARGS__)
#define GROUND_LOG_WRN(...)   LOG_WRN(__VA_ARGS__)
#define GROUND_LOG_ERR(...)   LOG_ERR(__VA_ARGS__)

/* A log line that is also a debug EVENT: with CONFIG_DEMO_BLE_DEBUG it is
 * mirrored into the wireless text stream (ble_debug.h) for untethered
 * runs. Kept to state changes — the 1 Hz trace stays serial-only (the
 * status packet carries its numbers). */
#ifdef CONFIG_DEMO_BLE_DEBUG
#include "ble_debug.h"
#define GROUND_EVT(level, ...)               \
    do {                                     \
        LOG_##level(__VA_ARGS__);            \
        ble_debug_printf(__VA_ARGS__);       \
    } while (0)
#else
#define GROUND_EVT(level, ...) LOG_##level(__VA_ARGS__)
#endif

#endif /* TAPESTRY_CUTEBOT_GROUND_CONFIG_H */
