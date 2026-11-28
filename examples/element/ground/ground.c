/*
 * ground.c — shared core for wheeled ground elements: tracking law,
 * discovery debouncer, status LED. See ground.h; tuning comes from the
 * platform's ground_config.h.
 *
 * Moved from examples/element/cutebot/src/formation.c unchanged apart from
 * names: Cutebot builds the same arithmetic from the same constants.
 */

#include "ground.h"
#include "ground_config.h"

/* The field is [0, GROUND_FIELD_MAX_X] x [0, GROUND_FIELD_MAX_Y]: the
 * square WORLD_SIZE unless the platform's ground_config.h narrows one side
 * (a rectangular arena drawn inside the square logical world). */
#ifndef GROUND_FIELD_MAX_X
#define GROUND_FIELD_MAX_X WORLD_SIZE
#endif
#ifndef GROUND_FIELD_MAX_Y
#define GROUND_FIELD_MAX_Y WORLD_SIZE
#endif

#include <math.h>

GROUND_LOG_MODULE();

/* ── Helpers ─────────────────────────────────────────────────────────────── */

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/*
 * ground_arena_fence — veto the OUTWARD component of a commanded force
 * once the (dead-reckoning) position estimate is within
 * GROUND_FENCE_MARGIN of an edge. Component-wise, not radial: near a
 * corner this can leave a force that still has an inward-diagonal
 * component, which reads as "sliding along the wall" rather than a clean
 * bounce — acceptable for a safety backstop, not a precision behavior.
 *
 * See GROUND_FENCE_MARGIN (ground.h; the Cutebot's formation.h
 * DEMO_ARENA_FENCE_MARGIN doc) for what this can and
 * cannot guarantee: it bounds commanded travel relative to THIS robot's
 * own estimate, which is not the same as bounding it relative to the
 * physical board if the estimate has already drifted. */
static void ground_arena_fence(const ground_pose_t *pose, float *fx, float *fy)
{
    if (pose->x < GROUND_FENCE_MARGIN && *fx < 0.0f) {
        *fx = 0.0f;
    }
    if (pose->x > GROUND_FIELD_MAX_X - GROUND_FENCE_MARGIN && *fx > 0.0f) {
        *fx = 0.0f;
    }
    if (pose->y < GROUND_FENCE_MARGIN && *fy < 0.0f) {
        *fy = 0.0f;
    }
    if (pose->y > GROUND_FIELD_MAX_Y - GROUND_FENCE_MARGIN && *fy > 0.0f) {
        *fy = 0.0f;
    }
}

/* ── Discovery detection ("leak" / "spill") ────────────── */

void ground_discovery_init(ground_discovery_t *st)
{
    st->consecutive_dark_polls = 0;
    st->discovered             = false;
    st->confirm_polls          = (uint8_t)GROUND_DISCOVERY_CONFIRM_POLLS;
    st->holdoff_ms             = 0;
}

bool ground_discovery_motion_ok(ground_discovery_t *st, float speed_cmd,
                              uint32_t elapsed_ms)
{
    if (speed_cmd < -GROUND_DISCOVERY_MIN_SPEED) {
        st->holdoff_ms = GROUND_DISCOVERY_BACKUP_HOLDOFF_MS;
    } else if (st->holdoff_ms > elapsed_ms) {
        st->holdoff_ms -= elapsed_ms;
    } else {
        st->holdoff_ms = 0;
    }
    return st->holdoff_ms == 0 && speed_cmd > GROUND_DISCOVERY_MIN_SPEED;
}

bool ground_discovery_detect(ground_discovery_t *st, bool dark_now)
{
    if (st->discovered) {
        return true;   /* sticky — never re-evaluates once confirmed */
    }

    if (dark_now) {
        st->consecutive_dark_polls++;
    } else {
        st->consecutive_dark_polls = 0;
    }

    if (st->consecutive_dark_polls >= st->confirm_polls) {
        st->discovered = true;
        GROUND_LOG_INF("discovery: target confirmed after %u consecutive dark polls",
                (unsigned)st->consecutive_dark_polls);
    }

    return st->discovered;
}

bool ground_discovery_in_safe_zone(const ground_pose_t *pose)
{
    return pose->x >= GROUND_SAFE_ZONE_MARGIN && pose->x <= (GROUND_FIELD_MAX_X - GROUND_SAFE_ZONE_MARGIN) &&
           pose->y >= GROUND_SAFE_ZONE_MARGIN && pose->y <= (GROUND_FIELD_MAX_Y - GROUND_SAFE_ZONE_MARGIN);
}

/* ── Force → twist projection (shared by ground_drive_straight and
 * ground_track_target) ─────────────────────────────────────────────────────
 *
 * Projects a world-frame force/velocity vector (fx, fy) onto the robot
 * frame and converts it to a normalized [-1,1] speed/rate twist, applying
 * the same stiction floor both callers need — written once since it has
 * nothing to do with WHERE the force came from.
 *
 *   Robot forward axis in world frame: (cos h, sin h)
 *   Robot left    axis in world frame: (-sin h, cos h)
 *   f_fwd > 0 → move forward
 *   f_lat > 0 → force is to the robot's left → turn left
 *
 * Both wheels must clear stiction independently. Substrate computes:
 * left = speed - turn, right = speed + turn. The inner wheel
 * (speed - |turn|) stalls if speed <= |turn| + GROUND_MIN_STICTION, causing an
 * uncontrolled pivot and rapid heading error in dead-reckoning. Fix: boost
 * forward speed so the inner wheel always reaches GROUND_MIN_STICTION. For
 * in-place turns (speed==0), snap the turn command itself to GROUND_MIN_STICTION
 * so both wheels overcome stiction.
 */
static void ground_force_to_twist(const ground_pose_t *pose, float fx, float fy,
                                 float max_speed, float max_turn,
                                 float *speed_out, float *rate_out)
{
    float cos_h = cosf(pose->heading);
    float sin_h = sinf(pose->heading);
    float f_fwd = fx *  cos_h + fy * sin_h;
    float f_lat = fx * -sin_h + fy * cos_h;

    /* f_fwd / hypotf(f_fwd, f_lat) is cos(bearing error) — the force
     * magnitude is rotation-invariant, so this needs no atan2. Near the
     * 90-degree singularity, f_fwd sits close to its own zero crossing:
     * any small heading-estimate noise flips its sign, which flips
     * speed's sign every tick. Real hardware hit exactly this on a >90
     * degree re-form turn (2026-09-22 bench log: spd flipped +-0.34
     * nearly every 160 ms tick for 14s straight, dist barely moved) —
     * Cutebot Pro's firmware floor turns every nonzero speed command into
     * a real ~20+ cm/s move, so each sign flip is a full-speed reversal,
     * and that corrupts the closed-loop heading estimate (fed from real,
     * never-settled encoder readings), which sustains the flip instead of
     * letting it damp out. Fix: near that bearing, stop translating and
     * rotate in place until pointed clearly enough to resume. */
    float force_mag = hypotf(f_fwd, f_lat);
    if (force_mag > 0.0f &&
        fabsf(f_fwd) < GROUND_TRACK_ROTATE_IN_PLACE_COS_MAX * force_mag) {
        f_fwd = 0.0f;
    }

    float speed = clampf(f_fwd * GROUND_FORCE_TO_SPEED, -max_speed, max_speed);
    float turn  = clampf(f_lat * GROUND_TURN_GAIN / GROUND_TURN_SPACING,
                         -max_turn, max_turn);

    float abs_turn = fabsf(turn);
    float needed   = (float)GROUND_MIN_STICTION + abs_turn;
    if (speed > 0.0f && speed < needed) {
        speed = needed;
    } else if (speed < 0.0f && -speed < needed) {
        speed = -needed;
    } else if (speed == 0.0f && abs_turn > 0.0f && abs_turn < (float)GROUND_MIN_STICTION) {
        turn = (turn > 0.0f) ? (float)GROUND_MIN_STICTION : -(float)GROUND_MIN_STICTION;
    }

    *speed_out = speed / GROUND_TWIST_SCALE;
    *rate_out  = turn  / GROUND_TWIST_SCALE;
}

/* ── Straight-line drive (isolated motion-primitive testing) ─────────────── */

void ground_drive_straight(const ground_pose_t *pose,
                          float *speed_out, float *rate_out)
{
    float fx = GROUND_TRACK_MAX_FORCE * cosf(pose->heading);
    float fy = GROUND_TRACK_MAX_FORCE * sinf(pose->heading);

    /* Same fence ground_track_target() uses — the only thing in this
     * function's whole path that can stop it besides running off the
     * board unbounded. No peer repulsion here at all: this function
     * never looks at wm, by design (see its header doc). */
    ground_arena_fence(pose, &fx, &fy);
    ground_force_to_twist(pose, fx, fy, GROUND_TWIST_MAX_SPEED, GROUND_TWIST_MAX_TURN, speed_out, rate_out);
}

/* ── Choreo tracking (see ground.h) ───────────────────────────────────── */

void ground_track_target(const world_model_t *wm,
                        const ground_pose_t *pose,
                        float target_x, float target_y,
                        float *speed_out, float *rate_out)
{
    float dx   = target_x - pose->x;
    float dy   = target_y - pose->y;
    float dist = sqrtf(dx * dx + dy * dy);

    if (dist < GROUND_TRACK_ARRIVE_EPS) {
        /* Close enough — stop rather than let the residual attraction
         * force get overridden by ground_force_to_twist's stiction floor
         * into a nonzero creep (see the Cutebot's formation.h DEMO_TRACK_ARRIVE_EPS
         * doc). */
        *speed_out = 0.0f;
        *rate_out  = 0.0f;
        return;
    }

    /* Attraction: full GROUND_TRACK_MAX_FORCE beyond GROUND_TRACK_SLOW_RADIUS,
     * ramping linearly to 0 inside it (trapezoidal approach profile). */
    float mag = (dist > GROUND_TRACK_SLOW_RADIUS)
                ? GROUND_TRACK_MAX_FORCE
                : GROUND_TRACK_MAX_FORCE * (dist / GROUND_TRACK_SLOW_RADIUS);
    float fx = mag * (dx / dist);
    float fy = mag * (dy / dist);

    /* Emergency repulsion backstop — see the Cutebot's formation.h DEMO_TRACK_MIN_SEP doc. Repulsion
     * only (no attraction term): the target above already IS the
     * attraction. */
    bool repelled = false;
    for (int i = 0; i < MAX_ELEMENTS; i++) {
        const wm_entry_t *e = &wm->entries[i];
        /* A stationary peer keeps its own, smaller keep-out and still
         * counts when stale — see GROUND_TRACK_STATIONARY_SEP. */
        bool stationary = element_is_stationary(e);
        if (!e->is_active || e->is_self || (e->is_stale && !stationary)) {
            continue;
        }
        float sep = stationary ? GROUND_TRACK_STATIONARY_SEP : GROUND_TRACK_MIN_SEP;
        float k   = stationary ? GROUND_TRACK_STATIONARY_K : GROUND_TRACK_EMERGENCY_K;

        float pdx  = e->state.position.x - pose->x;
        float pdy  = e->state.position.y - pose->y;
        float pdist = sqrtf(pdx * pdx + pdy * pdy);

        if (pdist < 0.01f || pdist >= sep) {
            continue;
        }

        float force = (sep - pdist) * k;
        fx -= force * (pdx / pdist);
        fy -= force * (pdy / pdist);
        repelled = true;
    }

    /* See the Cutebot's formation.h DEMO_TRACK_REPEL_DEADBAND doc — holds rather
     * than letting ground_force_to_twist's stiction floor turn a near-
     * cancelled residual into a full-speed lurch that flips sign again
     * next tick. */
    if (repelled) {
        float net_mag = sqrtf(fx * fx + fy * fy);
        if (net_mag < GROUND_TRACK_REPEL_DEADBAND) {
            *speed_out = 0.0f;
            *rate_out  = 0.0f;
            return;
        }
    }

    ground_arena_fence(pose, &fx, &fy);
    ground_force_to_twist(pose, fx, fy, GROUND_TWIST_MAX_SPEED, GROUND_TWIST_MAX_TURN, speed_out, rate_out);

    GROUND_LOG_DBG("choreo cmd=(%.2f,%.2f) dist=%.2f spd=%.2f rate=%.2f",
            (double)target_x, (double)target_y,
            (double)dist, (double)*speed_out, (double)*rate_out);
}

/* ── LED feedback ─────────────────────────────────────────────────────────── */

void ground_set_leds(const world_model_t *wm, substrate_signal_t step_indicator)
{
    if (step_indicator != SUBSTRATE_SIGNAL_NONE) {
        substrate_set_signal(step_indicator);
        return;
    }

    int fresh  = 0;
    int active = 0;

    for (int i = 0; i < MAX_ELEMENTS; i++) {
        const wm_entry_t *e = &wm->entries[i];
        if (!e->is_active || e->is_self) {
            continue;
        }
        active++;
        if (!e->is_stale) {
            fresh++;
        }
    }

    static int last_fresh  = -1;
    static int last_active = -1;
    if (fresh != last_fresh || active != last_active) {
        GROUND_LOG_INF("peers fresh=%d active=%d", fresh, active);
        last_fresh  = fresh;
        last_active = active;
    }

    substrate_signal_t sig;
    if      (active == 0)      sig = SUBSTRATE_SIGNAL_FAILED;    /* isolated        */
    else if (fresh  <  active) sig = SUBSTRATE_SIGNAL_DEGRADED;  /* some stale      */
    else                       sig = SUBSTRATE_SIGNAL_ACTIVE;    /* all fresh       */
    substrate_set_signal(sig);
}
