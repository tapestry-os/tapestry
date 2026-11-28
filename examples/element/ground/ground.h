/*
 * ground.h — shared core for wheeled ground elements (Cutebot, DotBot, ...)
 *
 * The platform-neutral part of a ground robot running a Choreo: the
 * go-to-point tracking law that turns an L6/L7 MOVE_TO_POINT directive
 * into a (speed, turn-rate) command, the discovery debouncer that turns a
 * stream of "is the target under me?" polls into one confirmed find, and
 * the peer-status LED. C99, no RTOS calls: each platform feeds it a pose
 * and sensor flags and applies the command it returns.
 *
 * CONFIGURATION — each platform puts a "ground_config.h" on the include
 * path of ground.c. It defines every GROUND_* tuning macro listed below,
 * in that platform's logical units ([0, WORLD_SIZE], csm.h), and the
 * logging hooks:
 *
 *   Tracking (ground_track_target):
 *     GROUND_TRACK_MAX_FORCE        attraction force beyond SLOW_RADIUS
 *     GROUND_TRACK_SLOW_RADIUS      attraction ramps to 0 inside this
 *     GROUND_TRACK_ARRIVE_EPS       zero command inside this distance
 *     GROUND_TRACK_MIN_SEP          robot-robot emergency repulsion range
 *     GROUND_TRACK_EMERGENCY_K      ... and gain
 *     GROUND_TRACK_STATIONARY_SEP   keep-out around a stationary element
 *     GROUND_TRACK_STATIONARY_K     ... and gain
 *     GROUND_TRACK_REPEL_DEADBAND   hold when repelled and |net| < this
 *     GROUND_TRACK_ROTATE_IN_PLACE_COS_MAX
 *                                   rotate in place while |cos(bearing
 *                                   error)| is below this
 *     GROUND_FENCE_MARGIN           veto outward force this close to an edge
 *     GROUND_FIELD_MAX_X/_Y         optional: the field's far edges, for a
 *                                   rectangular arena (default WORLD_SIZE)
 *   Force -> twist (shared by both drive functions):
 *     GROUND_FORCE_TO_SPEED, GROUND_TURN_GAIN, GROUND_TURN_SPACING
 *                                   speed = f_fwd * FORCE_TO_SPEED,
 *                                   turn  = f_lat * TURN_GAIN / TURN_SPACING
 *     GROUND_TWIST_MAX_SPEED, GROUND_TWIST_MAX_TURN
 *                                   clamps on speed and turn
 *     GROUND_MIN_STICTION           smallest nonzero wheel command (integer,
 *                                   same unit as the clamps; 0 = none)
 *     GROUND_TWIST_SCALE            divisor from that unit to the normalized
 *                                   [-1, 1] command substrate_move() takes
 *   Discovery:
 *     GROUND_DISCOVERY_CONFIRM_POLLS, GROUND_DISCOVERY_BACKUP_HOLDOFF_MS,
 *     GROUND_DISCOVERY_MIN_SPEED, GROUND_SAFE_ZONE_MARGIN
 *   Logging:
 *     GROUND_LOG_MODULE()           module declaration for ground.c (may be empty)
 *     GROUND_LOG_DBG(...), GROUND_LOG_INF(...)
 *
 * The Cutebot's src/ground_config.h maps these onto its formation.h
 * values, whose comments record how each was tuned on hardware.
 */

#ifndef TAPESTRY_ELEMENT_GROUND_H
#define TAPESTRY_ELEMENT_GROUND_H

#include <stdbool.h>
#include <stdint.h>
#include <tapestry/csm.h>
#include <tapestry/substrate.h>

/* Pose estimate in logical world coordinates. */
typedef struct {
    float x;        /* [0, WORLD_SIZE] */
    float y;
    float heading;  /* radians, 0 = +x */
} ground_pose_t;

/* ── Tracking ────────────────────────────────────────────────────────────── */

/*
 * ground_track_target — drive toward one commanded world point, e.g. a FORM
 * step's ring vertex or a HOLD step's captured station (choreo.h
 * TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT). Turn-then-drive law: attraction
 * points at the target (ramping down inside GROUND_TRACK_SLOW_RADIUS,
 * zeroed inside GROUND_TRACK_ARRIVE_EPS), summed with emergency repulsion
 * from any fresh peer closer than GROUND_TRACK_MIN_SEP (stationary peers:
 * GROUND_TRACK_STATIONARY_SEP, even when stale), fenced at the arena edge,
 * then projected onto the robot frame. Stateless: every call recomputes
 * from `pose` and `wm`.
 *
 * Outputs are normalized for substrate_move(): speed_out is linear.x,
 * rate_out is angular.z.
 */
void ground_track_target(const world_model_t *wm,
                         const ground_pose_t *pose,
                         float target_x,
                         float target_y,
                         float *speed_out,
                         float *rate_out);

/*
 * ground_drive_straight — constant forward force along the current heading
 * (GROUND_TRACK_MAX_FORCE), through the same arena fence, and nothing else:
 * no target, no peers. For single-motion-primitive bench tests.
 */
void ground_drive_straight(const ground_pose_t *pose,
                           float *speed_out,
                           float *rate_out);

/* ── Discovery ("is the target under me?") ───────────────────────────────── */

typedef struct {
    uint8_t  consecutive_dark_polls;
    bool     discovered;
    /* Consecutive positive polls needed to confirm. ground_discovery_init()
     * sets GROUND_DISCOVERY_CONFIRM_POLLS; set 1 for a target crossed in well
     * under one poll, and feed "seen since the last poll" as the input. */
    uint8_t  confirm_polls;
    /* Remaining backup hold-off, ms (GROUND_DISCOVERY_BACKUP_HOLDOFF_MS). */
    uint32_t holdoff_ms;
} ground_discovery_t;

/* Not discovered, no polls counted, default confirm count, no hold-off. */
void ground_discovery_init(ground_discovery_t *st);

/*
 * ground_discovery_motion_ok — call once per tick before
 * ground_discovery_detect() with this tick's speed command and period.
 * True only while moving forward and not within the hold-off that any
 * reverse command (re)starts: a robot that is reversing, stopped, lifted
 * or carried must not discover.
 */
bool ground_discovery_motion_ok(ground_discovery_t *st, float speed_cmd,
                                uint32_t elapsed_ms);

/*
 * ground_discovery_detect — feed one poll ("target under me now?"), get back
 * whether the find is confirmed. Sticky: once true, always true.
 */
bool ground_discovery_detect(ground_discovery_t *st, bool dark_now);

/*
 * ground_discovery_in_safe_zone — is the pose at least GROUND_SAFE_ZONE_MARGIN
 * inside every arena edge? A sensor that cannot tell "target" from "off the
 * edge" must only be trusted here; the caller gates its poll on this.
 */
bool ground_discovery_in_safe_zone(const ground_pose_t *pose);

/* ── Status signal ───────────────────────────────────────────────────────── */

/*
 * ground_set_leds — the Choreo step's indicator if it declares one
 * (choreo_current_indicator(); SUBSTRATE_SIGNAL_NONE = no override), else
 * peer visibility: no peers FAILED, some stale DEGRADED, all fresh ACTIVE.
 */
void ground_set_leds(const world_model_t *wm, substrate_signal_t step_indicator);

#endif /* TAPESTRY_ELEMENT_GROUND_H */
