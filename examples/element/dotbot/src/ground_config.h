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
 * and DOTBOT_W_MAX_RAD_S, and Inria's wheel speed loop tracks them closely,
 * so there is no stiction floor (GROUND_MIN_STICTION 0), unlike the
 * Cutebot's open-loop motor percent.
 */

#ifndef TAPESTRY_DOTBOT_GROUND_CONFIG_H
#define TAPESTRY_DOTBOT_GROUND_CONFIG_H

#include <zephyr/logging/log.h>   /* zephyr_compat: dotbot_log() */

#include "substrate_dotbot.h"

#define DOTBOT_MM(mm) ((float)(mm) / DOTBOT_MM_PER_UNIT)

/* ── Tracking ────────────────────────────────────────────────────────────── */
#define GROUND_TRACK_MAX_FORCE        40.0f
#define GROUND_TRACK_SLOW_RADIUS      DOTBOT_MM(120)
#define GROUND_TRACK_ARRIVE_EPS       DOTBOT_MM(25)
#define GROUND_TRACK_MIN_SEP          DOTBOT_MM(320)
#define GROUND_TRACK_EMERGENCY_K      4.0f
#define GROUND_TRACK_STATIONARY_SEP   DOTBOT_MM(200)
#define GROUND_TRACK_STATIONARY_K     8.0f
#define GROUND_TRACK_REPEL_DEADBAND   5.0f
#define GROUND_FENCE_MARGIN           DOTBOT_MM(80)
#define GROUND_TRACK_ROTATE_IN_PLACE_COS_MAX 0.5f

/* ── Force -> twist (percent of DOTBOT_V_MAX_MM_S / DOTBOT_W_MAX_RAD_S) ───── */
#define GROUND_FORCE_TO_SPEED  0.6f
#define GROUND_TURN_GAIN       12.0f
#define GROUND_TURN_SPACING    DOTBOT_MM(500)
#define GROUND_MIN_STICTION    0
#define GROUND_TWIST_MAX_SPEED 50.0f    /* 150 mm/s at the 300 mm/s default */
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
