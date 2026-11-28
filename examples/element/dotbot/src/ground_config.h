/*
 * ground_config.h — DotBot v3 tuning for the shared ground core
 * (examples/element/ground/ground.h, ground_element.h list every macro).
 *
 * Distances are logical units of the LH2 field: DOTBOT_MM_PER_UNIT mm each
 * (20 mm on the default 2 m field, substrate_dotbot.h). DOTBOT_MM() writes
 * them in millimetres, which is how the Cutebot's values were tuned
 * (element/cutebot/src/formation.h records why each is what it is); they
 * start from the same physical sizes and await DotBot hardware tuning.
 *
 * Twist: substrate_move() takes speed/rate normalized to DOTBOT_V_MAX_MM_S
 * and DOTBOT_W_MAX_RAD_S, and the DotBot wheel speed loop tracks them; below
 * ~20 mm/s a wheel it stalls, hence the GROUND_MIN_STICTION floor.
 */

#ifndef TAPESTRY_DOTBOT_GROUND_CONFIG_H
#define TAPESTRY_DOTBOT_GROUND_CONFIG_H

#include <zephyr/logging/log.h>   /* zephyr_compat: dotbot_log() */

#include "substrate_dotbot.h"

#define DOTBOT_MM(mm) ((float)(mm) / DOTBOT_MM_PER_UNIT)

/* The arena, mm (CMake sets both; default the square field). */
#ifndef DOTBOT_ARENA_W_MM
#define DOTBOT_ARENA_W_MM (100.0f * DOTBOT_MM_PER_UNIT)
#endif
#ifndef DOTBOT_ARENA_H_MM
#define DOTBOT_ARENA_H_MM (100.0f * DOTBOT_MM_PER_UNIT)
#endif

/* ── Tracking ────────────────────────────────────────────────────────────── */
#define GROUND_TRACK_MAX_FORCE        40.0f
/* Slow-down radius: ~1 s of cruise (120 mm was tuned at 72 mm/s). */
#define GROUND_TRACK_SLOW_RADIUS      DOTBOT_MM((DOTBOT_CRUISE_MM_S > 120.0f) ? DOTBOT_CRUISE_MM_S * 1.05f : 120.0f)
#define GROUND_TRACK_ARRIVE_EPS       DOTBOT_MM(25)
/* Emergency repulsion range: 150 mm, half a body length between two
 * 100 mm DotBots. The Cutebots' 320 mm kept a ring of 5+ DotBots from
 * closing (the ring's chord was shorter than this), and 200 mm left only a
 * ~190 mm patrol loop in a 7-robot tile. */
#define GROUND_TRACK_MIN_SEP          DOTBOT_MM(150)
#define GROUND_TRACK_EMERGENCY_K      4.0f
#define GROUND_TRACK_STATIONARY_SEP   DOTBOT_MM(200)
#define GROUND_TRACK_STATIONARY_K     8.0f
#define GROUND_TRACK_REPEL_DEADBAND   5.0f
#define GROUND_FENCE_MARGIN           DOTBOT_MM(80)
/* The arena (CMake DOTBOT_ARENA_W_MM/_H_MM) may be narrower than the
 * square field on one side. */
#define GROUND_FIELD_MAX_X            DOTBOT_MM(DOTBOT_ARENA_W_MM)
#define GROUND_FIELD_MAX_Y            DOTBOT_MM(DOTBOT_ARENA_H_MM)
/* Align within ~25 degrees before driving: at 240 mm/s the old 60 degrees
 * became a ~13 cm arc past the target. */
#define GROUND_TRACK_ROTATE_IN_PLACE_COS_MAX 0.9f

/* ── Force -> twist (percent of DOTBOT_V_MAX_MM_S / DOTBOT_W_MAX_RAD_S) ───── */
/* Cruise: the speed at full tracking force (GROUND_TRACK_MAX_FORCE). The
 * Cutebots cruise near 238 mm/s (cutebot/src/formation.h); 0.6 here gave the
 * DotBot only 72 mm/s. CMake: DOTBOT_CRUISE_MM_S. */
#ifndef DOTBOT_CRUISE_MM_S
#define DOTBOT_CRUISE_MM_S     240.0f
#endif
#define GROUND_FORCE_TO_SPEED  (DOTBOT_CRUISE_MM_S * 100.0f / DOTBOT_V_MAX_MM_S / GROUND_TRACK_MAX_FORCE)
#define GROUND_TURN_GAIN       12.0f
#define GROUND_TURN_SPACING    DOTBOT_MM(500)
/* Turn floor, percent of DOTBOT_W_MAX_RAD_S: 8 = 0.48 rad/s, ~20 mm/s a
 * wheel, as DB_STEERING_SPIN_MIN_MM_S. Slower turns in place stall one
 * wheel and pivot on the other (the curl after an overshoot). */
#define GROUND_MIN_STICTION    8
#define GROUND_TWIST_MAX_SPEED (DOTBOT_CRUISE_MM_S * 100.0f / DOTBOT_V_MAX_MM_S)
#define GROUND_TWIST_MAX_TURN  30.0f    /* 1.8 rad/s */
#define GROUND_TWIST_SCALE     100.0f

/* ── Discovery ──────────────────────────────────────────────────────────────
 * A DotBot has no sensor for a real leak: it learns of one as a shared fact
 * from a peer. DOTBOT_VIRTUAL_LEAK (CMake option) gives it a pretend sensor —
 * a disc in the field (main.c) — for testing a lone robot. */
#define GROUND_DISCOVERY_CONFIRM_POLLS     2u
#define GROUND_DISCOVERY_BACKUP_HOLDOFF_MS 500u
#define GROUND_DISCOVERY_MIN_SPEED         0.02f
#define GROUND_SAFE_ZONE_MARGIN            DOTBOT_MM(100)
#ifdef DOTBOT_VIRTUAL_LEAK
#define GROUND_HAS_TARGET_SENSOR           1
#endif

/* ── Element loop ────────────────────────────────────────────────────────── */
/* The id blink is for placing robots by hand: dead reckoning only. With LH2
 * the robot's position is measured, and the blink would only delay joining. */
#ifdef DOTBOT_DEAD_RECKONING
#define GROUND_IDENTIFY_ON_NEGOTIATE 1
#else
#define GROUND_IDENTIFY_ON_NEGOTIATE 0
#endif
#ifndef GROUND_QUORUM_MIN
#define GROUND_QUORUM_MIN      1
#endif
#ifndef GROUND_QUORUM_TARGET
#define GROUND_QUORUM_TARGET   1
#endif
/* LH2 is a real absolute position sensor. */
#define GROUND_SCR_CAPS        (SCR_CAP_ACTUATOR | SCR_CAP_ABS_POSITION)
#define GROUND_FORM_BOUNDS_MARGIN DOTBOT_MM(200)

/* ── Logging (dotbot_log(): SwarmIT's log channel, `dotbot swarm monitor`) ─ */
#define GROUND_LOG_MODULE()
#define GROUND_ELEMENT_LOG_MODULE()
#define GROUND_LOG_DBG(...)   LOG_DBG(__VA_ARGS__)
#define GROUND_LOG_INF(...)   LOG_INF(__VA_ARGS__)
#define GROUND_LOG_WRN(...)   LOG_WRN(__VA_ARGS__)
#define GROUND_LOG_ERR(...)   LOG_ERR(__VA_ARGS__)
/* State-change events are rare and are what you watch a run by: always sent. */
#define GROUND_EVT(level, ...) dotbot_log(LOG_LEVEL_##level, __VA_ARGS__)

#endif /* TAPESTRY_DOTBOT_GROUND_CONFIG_H */
