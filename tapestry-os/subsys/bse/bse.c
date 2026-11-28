/*
 * bse.c — Tapestry L6 Behavior Synthesis Engine
 *
 * See bse.h for the full interface contract and v1.0 feature scope.
 *
 * All positions are real 3D (x, y, z) throughout — see position_t (csm.h).
 * Achievement and DISPERSE's spacing check are true 3D Euclidean distance.
 * FORM's shapes (CIRCLE/LINE/GRID) and SPIN stay planar by definition of
 * what those named patterns are, positioned at a real z; EXCHANGE reassigns
 * x/y stations only — z is deliberately NOT exchanged, staying fixed at
 * this element's own current altitude for the whole maneuver (see
 * exchange_capture()'s comment for why: walking two elements through each
 * other's altitude mid-swap would erode vertical separation exactly when
 * horizontal separation is also smallest). None of this is optional or
 * "z ignored if unset" — every goal always considers the real z it's given.
 *
 * What this implements:
 *   - Intent parsing: reads the active intent type.
 *   - Task decomposition (FORM): maps the FORM goal to per-element vertex
 *     assignments, N = active fresh element count, using intent.shape:
 *     CIRCLE (regular N-gon), LINE (evenly spaced on the X axis), or GRID
 *     (near-square rows/cols, radius as cell spacing) — all centered on
 *     intent.target (slid inside bse_set_form_bounds() if set).  Each
 *     element independently takes its slot from the minimum-total-distance
 *     assignment of participants to vertices; no coordination messages.
 *   - Task decomposition (EXCHANGE): rotate stations by slot_shift around
 *     the ID-sorted participant ring, over a SNAPSHOT of positions captured
 *     at activation; the commanded target travels a CCW arc about the
 *     snapshot centroid so mutual separation is preserved by construction.
 *   - HOLD: captures own position at activation and station-keeps there,
 *     UNLESS the intent it replaces just achieved a MOVE_TO_POINT goal —
 *     then it inherits that goal point instead (see bse_submit_intent()'s
 *     snapshot_prev_goal() and the HOLD case in bse_tick()), avoiding the
 *     achieve_eps slop and tracker overshoot a live-position capture would
 *     otherwise bake in as a permanent station offset.
 *   - Feedback controller (minimal): achievement predicate — own position
 *     within achieve_eps of the goal point for achieve_hold_ms, for every
 *     goal type except DISPERSE, which has no single goal point (see below).
 *   - For MOVE: offset-preserving translation — the
 *     formation's shape is preserved while its centroid travels to
 *     intent.target (own offset from the participant centroid is snapshot
 *     at activation).  A solo element has zero offset, so MOVE degenerates
 *     to CONVERGE — correct, there is nothing to preserve.
 *   - For CONVERGE: emits MOVE_TO_POINT to intent.target for all elements
 *     (deliberately collapses the formation — this is the "gather" goal).
 *   - For DISPERSE: emits MAINTAIN_SPRING with intent.radius as spacing.
 *     Achievement predicate is nearest-fresh-trusted-peer 3D distance >=
 *     spacing - achieve_eps, sustained for achieve_hold_ms; vacuously
 *     achieved with no peer visible. Safety-relevant 3D spacing math, not
 *     yet flight-validated — see the README caveat this mirrors.
 *   - For IDLE / unknown: emits IDLE.
 *
 * What this does NOT do:
 *   - Optimization across swarm (physics-aware planning, ML inference) —
 *     the EXCHANGE arc is a fixed geometric deconfliction rule, not a
 *     planner.  Out of scope for this implementation.
 *   - Path planning or obstacle avoidance.
 *   - Collective achievement aggregation: bse_goal_achieved() is own-goal
 *     only by design — the scope=all aggregation across peers is L7's
 *     job (choreo_collective_achieved() in choreo.c), one layer up.
 */

#include <tapestry/bse.h>
#include <string.h>
#include <math.h>

#define BSE_PI  3.14159265f

static element_id_t            s_self_id;
static tapestry_bse_intent_t   s_intent;
static tapestry_bse_directive_t s_directive;

/* Choreo SDK Design doc §7 tracks: which track (by index) THIS element is
 * currently active in — an L7 concept, but stored here rather than
 * threaded through every bse_tick() call, since a file-scope static that
 * defaults to 0 (matching every non-tracked script's implicit single
 * track) needs no signature changes anywhere.  Set via
 * bse_set_track_scope(); collect_participants() reads it to filter peers
 * by e->state.current_track == this, so FORM/EXCHANGE/MOVE only ever
 * counts peers actually helping the SAME track — see that function. */
static uint8_t s_track_scope;

/* ── Per-activation state ─────────────────────────────────────────────────── */
/*
 * bse_activation_t — everything an intent accumulates between the moment it
 * becomes active and the moment it is displaced.  Grouped rather than left
 * as loose file-scope statics for one reason: this is exactly the state a
 * preempting BSE has to save and restore.
 *
 * bse_submit_intent() resets this on every call, so a displaced intent is
 * simply forgotten. bse_preempt_intent()/bse_resume_intent() (below)
 * instead push/pop this struct on a bounded stack (s_parked_act) and
 * restore the preempted entry when the preempting intent completes —
 * nothing outside this struct needs to be saved for that to work, which is
 * why the push/pop pair only ever touches s_intent and this struct.
 *
 * Note what is deliberately NOT here: s_goal_pt / s_goal_pt_valid are
 * recomputed from scratch by every bse_tick(), so they are tick-scoped, not
 * activation-scoped, and a resumed intent regenerates them on its first
 * tick back.
 */
typedef struct {
    /* Feedback controller (achievement predicate) */
    bool     achieved;
    uint32_t achieve_accum_ms;

    /* HOLD: own station, captured at activation */
    bool                hold_captured;
    position_t hold_station;

    /* EXCHANGE: frozen snapshot + arc progress */
    bool                ex_captured;
    position_t ex_dest;       /* destination station (snapshot) */
    position_t ex_centroid;   /* snapshot centroid              */
    float               ex_theta0;     /* own start angle about centroid */
    float               ex_dtheta;     /* total CCW angle to travel      */
    float               ex_r0;         /* own start radius               */
    float               ex_r1;         /* destination radius             */
    float               ex_progress;   /* radians travelled so far       */

    /* MOVE: own offset from the participant centroid, snapshot at activation */
    bool                move_captured;
    position_t move_offset;   /* own anchor - snapshot centroid */

    /* FORM motion == SPIN: accumulated rotation since activation.  Pure
     * time integration — unaffected by frame/anchor motion, reset only on
     * a new activation, same as ex_progress accumulates EXCHANGE's arc. */
    float spin_theta;

    /* FORM motion == PATROL: which tile the patrol belongs to (slot index
     * and participant count; a change of either restarts a loop at the
     * nearest corner), the loop's current corner (-1 = not chosen yet), and
     * RANDOM's pending point as fractions of the tile plus its generator
     * (0 = not seeded yet). */
    int      patrol_slot;
    int      patrol_count;
    int      patrol_corner;
    bool     patrol_pt_valid;
    float    patrol_u, patrol_v;
    uint32_t patrol_rng;

    /* FORM/CONVERGE frame == ELEMENT: debounced anchor selector resolution
     * (bse.h's TAPESTRY_BSE_ANCHOR_HOLD_MS comment).  anchor_locked is the
     * currently-committed anchor id a directive is computed against;
     * anchor_candidate/anchor_candidate_ms track a differing raw selector
     * result until it has been stable long enough to be promoted. */
    bool          anchor_locked;
    element_id_t  anchor_locked_id;
    bool          anchor_candidate_valid;
    element_id_t  anchor_candidate_id;
    uint32_t      anchor_candidate_ms;

    /* anchor == LANDMARK: the same lock/candidate debounce, keyed by fact. */
    bool          landmark_locked;
    fact_key_t    landmark_locked_key;
    bool          landmark_candidate_valid;
    fact_key_t    landmark_candidate_key;
    uint32_t      landmark_candidate_ms;
} bse_activation_t;

static bse_activation_t s_act;

/* Tick-scoped: recomputed by every bse_tick(), never carried across one. */
static bool                s_goal_pt_valid;   /* goal point computed this tick */
static position_t s_goal_pt;
static bool                s_anchor_lost;     /* frame==ELEMENT couldn't resolve
                                                * this tick — see bse_anchor_lost() */

/* Snapshot of the OUTGOING intent's goal point, taken by
 * snapshot_prev_goal() the instant it is displaced — see that function and
 * the HOLD case in bse_tick(), the only reader.  Deliberately NOT part of
 * bse_activation_t: it describes the intent being REPLACED, not the one
 * activating, so it must survive reset_activation() (which bse_
 * submit_intent()/bse_preempt_intent() call immediately after capturing
 * this) rather than be cleared by it. */
static bool                s_prev_goal_valid;
static position_t s_prev_goal_pt;

/* ── Preemption stack ─────────────────────────────────────────────────────── */
/*
 * bse_preempt_intent()/bse_resume_intent() implement the extension point
 * bse_submit_intent()'s doc comment and bse_activation_t's comment above
 * describe: instead of discarding the displaced intent, save it and restore
 * it verbatim when the preempting intent completes.  A bounded stack, not a
 * singleton, on purpose — BSE_MAX_PREEMPT_DEPTH is 1 today (matches
 * choreo.c's CHOREO_MAX_PREEMPT_DEPTH), but nesting to N-deep later is
 * raising this constant and loosening one bound check, not a redesign: the
 * push/pop shape and s_intent/s_act split already generalize.  Tick-scoped
 * state (s_goal_pt/s_goal_pt_valid) is deliberately NOT saved here — it is
 * recomputed by every bse_tick() regardless of which intent is active, so
 * there is nothing to preserve across a push/pop.
 */
#define BSE_MAX_PREEMPT_DEPTH 1
static tapestry_bse_intent_t s_parked_intent[BSE_MAX_PREEMPT_DEPTH];
static bse_activation_t      s_parked_act[BSE_MAX_PREEMPT_DEPTH];
static int                   s_parked_depth;

/* ── Helpers ──────────────────────────────────────────────────────────────── */

static bool own_position(const world_model_t *wm, position_t *out)
{
    for (int i = 0; i < MAX_ELEMENTS; i++) {
        const wm_entry_t *e = &wm->entries[i];
        if (e->is_self) {
            *out = e->state.position;
            return true;
        }
    }
    return false;
}

/* Collect self + fresh, trusted, SAME-TRACK active peers, ID-sorted.
 * Returns count; fills ids[] and positions[] in sorted order, and writes
 * self's rank to *own_rank (-1 if self entry missing).
 *
 * Trust-filtered via scr_peer_is_trusted() — the same whitelist/anomaly
 * check scr_tick() applies when building its own candidate set — so the
 * rank and count computed here agree with scr->task_slot/swarm_size, and an
 * anomaly-excluded or non-whitelisted peer cannot steer formation geometry
 * (centroid, arc, vertex assignment) despite being excluded from quorum.
 *
 * Track-filtered via e->state.current_track == s_track_scope (§7, wire
 * v4): a peer gossiping a DIFFERENT track is helping a different
 * collective activity (or none) and must not be counted here, e.g. one
 * FORMing a shape shouldn't have its vertex count/positions skewed by a
 * peer that's off doing something else — see bse_set_track_scope().
 * s_track_scope defaults to 0, matching every peer's gossiped
 * current_track on a script with no tracks, so this is a no-op filter
 * for every existing (non-tracked) caller. */
static int collect_participants(const world_model_t *wm,
                                const scr_state_t *scr,
                                element_id_t ids[MAX_ELEMENTS],
                                position_t pos[MAX_ELEMENTS],
                                int *own_rank)
{
    int count = 0;

    for (int i = 0; i < MAX_ELEMENTS; i++) {
        const wm_entry_t *e = &wm->entries[i];
        /* element_is_participating() (not is_active alone) excludes a
         * self-declared-departed peer from swap-partner selection and
         * centroid math — a landed element's gossip stays alive on
         * purpose (main.c's flight-12 deadlock fix), so is_active alone
         * would keep counting it here forever. */
        bool participant = e->is_self ||
                           (element_is_participating(e) && !e->is_stale &&
                            scr_peer_is_trusted(scr, e->state.id) &&
                            e->state.current_track == s_track_scope);
        if (!participant) {
            continue;
        }
        if (count >= MAX_ELEMENTS) {
            break;
        }
        ids[count] = e->is_self ? s_self_id : e->state.id;
        pos[count] = e->state.position;
        count++;
    }

    /* Insertion sort by ID, positions carried along — MAX_ELEMENTS is small */
    for (int i = 1; i < count; i++) {
        element_id_t        kid = ids[i];
        position_t kp  = pos[i];
        int j = i - 1;
        while (j >= 0 && ids[j] > kid) {
            ids[j + 1] = ids[j];
            pos[j + 1] = pos[j];
            j--;
        }
        ids[j + 1] = kid;
        pos[j + 1] = kp;
    }

    *own_rank = -1;
    for (int i = 0; i < count; i++) {
        if (ids[i] == s_self_id) {
            *own_rank = i;
            break;
        }
    }
    return count;
}

/* ── FORM slots ───────────────────────────────────────────────────────────── */

/* bse_set_form_bounds(): the arena every FORM slot is kept inside.  Not
 * reset by bse_init() — an arena belongs to the deployment, not a script. */
static bool  s_form_bounds_set;
static float s_form_min_x, s_form_min_y, s_form_max_x, s_form_max_y;

/* TILES: tile k of `count` — centre as an UNROTATED offset from the frame
 * origin, and half width/height. Recursive halving (bse.h): split the
 * rectangle across its longer side (x on a tie) in proportion to the
 * count/2 tiles that go below or left of the cut and the rest, and recurse
 * into the part holding tile k. Every tile gets an equal share of the area. */
static void tiles_cell(int k, int count, float *ox, float *oy,
                       float *hx, float *hy)
{
    float x0 = -0.5f * s_intent.extent_x;
    float y0 = -0.5f * s_intent.extent_y;
    float w  = s_intent.extent_x;
    float h  = s_intent.extent_y;
    int   n  = count;
    while (n > 1) {
        int   n1   = n / 2;
        float frac = (float)n1 / (float)n;
        bool  in1  = k < n1;
        if (w >= h) {
            float w1 = w * frac;
            if (in1) {
                w = w1;
            } else {
                x0 += w1;
                w  -= w1;
            }
        } else {
            float h1 = h * frac;
            if (in1) {
                h = h1;
            } else {
                y0 += h1;
                h  -= h1;
            }
        }
        if (in1) {
            n = n1;
        } else {
            n -= n1;
            k -= n1;
        }
    }
    *hx = 0.5f * w;
    *hy = 0.5f * h;
    *ox = x0 + *hx;
    *oy = y0 + *hy;
}

/* Slot k of `count` for intent.shape, as an UNROTATED offset from the
 * frame origin. */
static void form_slot_offset(int k, int count, float *ox, float *oy)
{
    switch (s_intent.shape) {
    case TAPESTRY_BSE_SHAPE_TILES: {
        float hx, hy;
        tiles_cell(k, count, ox, oy, &hx, &hy);
        break;
    }
    case TAPESTRY_BSE_SHAPE_LINE:
        /* Evenly spaced along the X axis, spanning [-radius, +radius]. */
        *ox = (count > 1)
              ? -s_intent.radius
                + (2.0f * s_intent.radius) / (float)(count - 1) * (float)k
              : 0.0f;
        *oy = 0.0f;
        break;
    case TAPESTRY_BSE_SHAPE_GRID: {
        /* Near-square layout; radius reused as cell spacing. */
        int cols = (int)ceilf(sqrtf((float)count));
        int rows = (int)ceilf((float)count / (float)cols);
        *ox = ((float)(k % cols) - 0.5f * (float)(cols - 1)) * s_intent.radius;
        *oy = ((float)(k / cols) - 0.5f * (float)(rows - 1)) * s_intent.radius;
        break;
    }
    case TAPESTRY_BSE_SHAPE_CIRCLE:
    default: {
        float angle = 2.0f * BSE_PI * (float)k / (float)count;
        *ox = s_intent.radius * cosf(angle);
        *oy = s_intent.radius * sinf(angle);
        break;
    }
    }
}

/* Slide slot[0..n) along x (axis 0) or y (axis 1) so it fits [lo, hi];
 * a shape wider than the range is centred in it instead. */
static void form_fit_axis(position_t slot[], int n, int axis, float lo, float hi)
{
    float mn = INFINITY, mx = -INFINITY;
    for (int i = 0; i < n; i++) {
        float c = axis ? slot[i].y : slot[i].x;
        mn = fminf(mn, c);
        mx = fmaxf(mx, c);
    }
    float d = 0.0f;
    if (mx - mn > hi - lo) {
        d = 0.5f * (lo + hi) - 0.5f * (mn + mx);
    } else if (mn < lo) {
        d = lo - mn;
    } else if (mx > hi) {
        d = hi - mx;
    }
    for (int i = 0; i < n; i++) {
        if (axis) {
            slot[i].y += d;
        } else {
            slot[i].x += d;
        }
    }
}

/*
 * Which slot participant `who` takes: the assignment minimizing the total
 * distance from participants to slots (Hungarian algorithm, shortest
 * augmenting paths, O(n^3)).  Every element runs it on the same ID-sorted
 * participant list, so they agree up to their differing views of peer
 * positions.  Minimum total distance means no two straight paths cross,
 * and an element driving straight at its slot only makes its own
 * assignment cheaper, so the answer does not flip mid-transit.  Ties go
 * to the lower slot index.  noinline: its ~0.8 KB of scratch stays off
 * bse_tick()'s frame for every other intent.
 */
static __attribute__((noinline))
int form_assign_slot(const position_t pos[], const position_t slot[],
                     int n, int who)
{
    /* 1-based: p[j] is the participant (1..n) holding slot j, 0 = none. */
    float u[MAX_ELEMENTS + 1], v[MAX_ELEMENTS + 1], minv[MAX_ELEMENTS + 1];
    int   p[MAX_ELEMENTS + 1], way[MAX_ELEMENTS + 1];
    bool  used[MAX_ELEMENTS + 1];

    for (int j = 0; j <= n; j++) {
        u[j] = v[j] = 0.0f;
        p[j] = way[j] = 0;
    }
    for (int i = 1; i <= n; i++) {
        p[0] = i;
        int j0 = 0;
        for (int j = 0; j <= n; j++) {
            minv[j] = INFINITY;
            used[j] = false;
        }
        do {
            used[j0] = true;
            int   i0 = p[j0], j1 = 0;
            float delta = INFINITY;
            for (int j = 1; j <= n; j++) {
                if (used[j]) {
                    continue;
                }
                float dx = pos[i0 - 1].x - slot[j - 1].x;
                float dy = pos[i0 - 1].y - slot[j - 1].y;
                float dz = pos[i0 - 1].z - slot[j - 1].z;
                float cur = sqrtf(dx * dx + dy * dy + dz * dz) - u[i0] - v[j];
                if (cur < minv[j]) {
                    minv[j] = cur;
                    way[j]  = j0;
                }
                if (minv[j] < delta) {
                    delta = minv[j];
                    j1    = j;
                }
            }
            for (int j = 0; j <= n; j++) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j]    -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        } while (p[j0] != 0);
        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0    = j1;
        } while (j0 != 0);
    }
    for (int j = 1; j <= n; j++) {
        if (p[j] == who + 1) {
            return j - 1;
        }
    }
    return who;   /* unreachable: every participant holds a slot */
}

/* ── Frames and anchors (FORM / CONVERGE, bse.h §5) ──────────────────────── */

/* Current position of element `id` among self + fresh trusted peers, or
 * false if not currently resolvable (gone, stale, or excluded). */
static bool lookup_anchor_position(const world_model_t *wm,
                                   const scr_state_t *scr,
                                   element_id_t id,
                                   position_t *out)
{
    for (int i = 0; i < MAX_ELEMENTS; i++) {
        const wm_entry_t *e = &wm->entries[i];
        if (e->is_self) {
            if (id == s_self_id) {
                *out = e->state.position;
                return true;
            }
            continue;
        }
        if (element_is_participating(e) && !e->is_stale && e->state.id == id &&
            scr_peer_is_trusted(scr, id)) {
            *out = e->state.position;
            return true;
        }
    }
    return false;
}

/* This tick's raw (undebounced) anchor selector → an element id.  Does NOT
 * check whether that id currently has a resolvable position — see
 * lookup_anchor_position() for that split (see resolve_effective_target()'s
 * comment for why they're separate).  Ties (LOWEST_ENERGY) break by lowest
 * id: every element must derive the SAME anchor id from the same world-
 * model snapshot (P4) — an undeterministic tiebreak would let elements
 * disagree on who the anchor is. */
static bool resolve_anchor_selector(const world_model_t *wm,
                                    const scr_state_t *scr,
                                    element_id_t *out_id)
{
    switch (s_intent.anchor) {
    case TAPESTRY_BSE_ANCHOR_SELF:
        *out_id = s_self_id;
        return true;

    case TAPESTRY_BSE_ANCHOR_ID:
        *out_id = s_intent.anchor_id;
        return true;

    case TAPESTRY_BSE_ANCHOR_LEADER: {
        element_id_t leader = scr_get_leader(scr);
        if (leader == ELEMENT_ID_INVALID) {
            return false;
        }
        *out_id = leader;
        return true;
    }

    case TAPESTRY_BSE_ANCHOR_LOWEST_ENERGY: {
        bool         found      = false;
        int          min_energy = 0;
        element_id_t min_id     = 0;
        for (int i = 0; i < MAX_ELEMENTS; i++) {
            const wm_entry_t *e = &wm->entries[i];
            bool candidate = e->is_self ||
                             (e->is_active && !e->is_stale &&
                              scr_peer_is_trusted(scr, e->state.id));
            if (!candidate) {
                continue;
            }
            element_id_t id     = e->is_self ? s_self_id : e->state.id;
            int          energy = e->state.energy_level;
            if (!found || energy < min_energy ||
                (energy == min_energy && id < min_id)) {
                found      = true;
                min_energy = energy;
                min_id     = id;
            }
        }
        if (!found) {
            return false;
        }
        *out_id = min_id;
        return true;
    }

    default:
        /* LANDMARK is a fact, not an element — resolve_effective_target()
         * handles it (resolve_landmark()) before ever calling this. */
        return false;
    }
}

/* TAPESTRY_BSE_ANCHOR_LANDMARK (bse.h): the live fact at the intent's
 * (type, rank), with the anchor debounce keyed by fact.  Returns false
 * while no such fact is held. */
static bool resolve_landmark(const world_model_t *wm, position_t *out)
{
    fact_t raw;
    fact_t held;

    if (!wm_fact_find(wm, s_intent.landmark_type, s_intent.landmark_rank, &raw)) {
        s_act.landmark_locked          = false;
        s_act.landmark_candidate_valid = false;
        return false;
    }

    bool locked_live = s_act.landmark_locked &&
                       wm_fact_get(wm, &s_act.landmark_locked_key, &held) &&
                       (held.flags & FACT_RETRACTED) == 0u;

    if (locked_live && fact_key_equal(&raw.key, &s_act.landmark_locked_key)) {
        s_act.landmark_candidate_valid = false;   /* stable */
        *out = raw.pos;
        return true;
    }
    if (!locked_live) {
        /* First resolution, or the locked fact is gone: nothing stable to
         * protect, so take the rank's current holder at once. */
        s_act.landmark_locked          = true;
        s_act.landmark_locked_key      = raw.key;
        s_act.landmark_candidate_valid = false;
        *out = raw.pos;
        return true;
    }

    /* A different live fact now holds the rank: adopt it only once it has
     * held for the anchor hold time; until then keep the locked one. */
    if (s_act.landmark_candidate_valid &&
        fact_key_equal(&s_act.landmark_candidate_key, &raw.key)) {
        s_act.landmark_candidate_ms += WM_CYCLE_MS;
    } else {
        s_act.landmark_candidate_key   = raw.key;
        s_act.landmark_candidate_ms    = 0;
        s_act.landmark_candidate_valid = true;
    }
    if (s_act.landmark_candidate_ms >= TAPESTRY_BSE_ANCHOR_HOLD_MS) {
        s_act.landmark_locked_key      = raw.key;
        s_act.landmark_candidate_valid = false;
        *out = raw.pos;
    } else {
        *out = held.pos;
    }
    return true;
}

/*
 * Resolve the effective FORM/CONVERGE target for this tick, per
 * intent.frame (bse.h).  ABSOLUTE returns intent.target unchanged — never
 * fails, and is the zero/default value so every existing caller is
 * unaffected.  COLLECTIVE returns the live participant centroid (fails
 * only if there are literally no participants, which never happens since
 * self always counts).  ELEMENT resolves and DEBOUNCES the anchor selector
 * (bse.h's TAPESTRY_BSE_ANCHOR_HOLD_MS) and fails while no anchor has ever
 * stabilized.
 *
 * The selector→id and id→position steps are deliberately split
 * (resolve_anchor_selector() / lookup_anchor_position()): debouncing is
 * about choosing between competing VALID anchor candidates (e.g. a
 * leadership flip or a lowest-energy tie see-sawing) — it is NOT meant to
 * mask an anchor that has genuinely disappeared (no election yet, an
 * explicit id that was never fresh).  That case fails immediately, same
 * as EXCHANGE's own can't-compute-this-tick HOLD fallback; L4's own
 * staleness threshold already smooths transient gossip gaps for the
 * peer-lookup side.
 */
static bool resolve_effective_target(const world_model_t *wm,
                                     const scr_state_t *scr,
                                     position_t *out)
{
    if (s_intent.frame == TAPESTRY_BSE_FRAME_ABSOLUTE) {
        *out = s_intent.target;
        return true;
    }

    if (s_intent.frame == TAPESTRY_BSE_FRAME_COLLECTIVE) {
        element_id_t        ids[MAX_ELEMENTS];
        position_t pos[MAX_ELEMENTS];
        int                 rank;
        int count = collect_participants(wm, scr, ids, pos, &rank);
        if (count == 0) {
            return false;
        }
        float cx = 0.0f, cy = 0.0f, cz = 0.0f;
        for (int i = 0; i < count; i++) {
            cx += pos[i].x;
            cy += pos[i].y;
            cz += pos[i].z;
        }
        out->x = cx / (float)count;
        out->y = cy / (float)count;
        out->z = cz / (float)count;
        return true;
    }

    /* TAPESTRY_BSE_FRAME_ELEMENT.  Every path below funnels through
     * `resolved` so bse_anchor_lost() (the CHOREO_EVENT_ANCHOR_LOST
     * source) has one place to be set, instead of repeating it at every
     * return. */
    bool resolved = false;
    element_id_t raw_id;
    if (s_intent.anchor == TAPESTRY_BSE_ANCHOR_LANDMARK) {
        resolved = resolve_landmark(wm, out);
    } else if (!resolve_anchor_selector(wm, scr, &raw_id)) {
        s_act.anchor_locked          = false;
        s_act.anchor_candidate_valid = false;
    } else if (s_act.anchor_locked && raw_id == s_act.anchor_locked_id) {
        s_act.anchor_candidate_valid = false;   /* stable — no pending switch */
        resolved = lookup_anchor_position(wm, scr, raw_id, out);
    } else {
        /* raw_id differs from the locked anchor (or nothing locked yet). */
        if (s_act.anchor_candidate_valid && s_act.anchor_candidate_id == raw_id) {
            s_act.anchor_candidate_ms += WM_CYCLE_MS;
        } else {
            s_act.anchor_candidate_id    = raw_id;
            s_act.anchor_candidate_ms    = 0;
            s_act.anchor_candidate_valid = true;
        }

        if (s_act.anchor_candidate_ms >= TAPESTRY_BSE_ANCHOR_HOLD_MS) {
            s_act.anchor_locked          = true;
            s_act.anchor_locked_id       = raw_id;
            s_act.anchor_candidate_valid = false;
            resolved = lookup_anchor_position(wm, scr, raw_id, out);
        } else if (s_act.anchor_locked) {
            /* Candidate not yet confirmed: keep using the still-locked
             * anchor (don't disturb a stable anchor for an unconfirmed
             * switch). */
            resolved = lookup_anchor_position(wm, scr, s_act.anchor_locked_id, out);
        }
        /* else: nothing locked yet — first-ever resolution waits out the
         * same hold time as any other switch; resolved stays false. */
    }

    if (!resolved) {
        s_anchor_lost = true;
    }
    return resolved;
}

/* PATROL RANDOM's generator: xorshift32, seeded from this element's id so
 * elements draw different points without sharing anything. A float in
 * [0, 1) from the top 24 bits. */
static float patrol_rand01(void)
{
    if (s_act.patrol_rng == 0u) {
        s_act.patrol_rng = 0x9E3779B9u ^ ((uint32_t)s_self_id + 1u) * 0x85EBCA6Bu;
        if (s_act.patrol_rng == 0u) {
            s_act.patrol_rng = 1u;
        }
    }
    uint32_t x = s_act.patrol_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s_act.patrol_rng = x;
    return (float)(x >> 8) * (1.0f / 16777216.0f);
}

/* PATROL: point (lx, ly) of a tile's own frame, placed in the world about
 * the tile's centre with the shape's rotation (c, s). */
static position_t patrol_place(position_t centre, float c, float s,
                               float lx, float ly)
{
    position_t p;
    p.x = centre.x + lx * c - ly * s;
    p.y = centre.y + lx * s + ly * c;
    p.z = centre.z;
    return p;
}

/*
 * PATROL (bse.h): the point this element drives to inside its tile.
 * centre is the tile's (placed, rotated) centre, (c, s) the shape's
 * rotation, hx/hy the tile's half size, slot/count which tile it is, own
 * this element's position.
 */
static position_t patrol_target(position_t centre, float c, float s,
                                float hx, float hy, int slot, int count,
                                position_t own)
{
    float inset = s_intent.patrol_inset > 0.0f
                  ? s_intent.patrol_inset
                  : 0.2f * fminf(2.0f * hx, 2.0f * hy);
    float ix  = fmaxf(hx - inset, 0.0f);
    float iy  = fmaxf(hy - inset, 0.0f);
    float eps = s_intent.achieve_eps > 0.0f
                ? s_intent.achieve_eps
                : TAPESTRY_BSE_ACHIEVE_EPS_DEFAULT;

    bool new_tile = slot != s_act.patrol_slot || count != s_act.patrol_count;
    s_act.patrol_slot  = slot;
    s_act.patrol_count = count;

    position_t p;
    if (s_intent.patrol == TAPESTRY_BSE_PATROL_RANDOM) {
        for (int draw = 0; draw < 2; draw++) {
            if (!s_act.patrol_pt_valid) {
                s_act.patrol_u        = patrol_rand01();
                s_act.patrol_v        = patrol_rand01();
                s_act.patrol_pt_valid = true;
            }
            p = patrol_place(centre, c, s, (2.0f * s_act.patrol_u - 1.0f) * ix,
                             (2.0f * s_act.patrol_v - 1.0f) * iy);
            if (hypotf(own.x - p.x, own.y - p.y) > eps) {
                break;
            }
            s_act.patrol_pt_valid = false;   /* reached: draw the next */
        }
        return p;
    }

    /* CCW / CW: the inset rectangle's corners, counter-clockwise from
     * bottom-left (y up). */
    static const float k_cx[4] = { -1.0f, 1.0f, 1.0f, -1.0f };
    static const float k_cy[4] = { -1.0f, -1.0f, 1.0f, 1.0f };
    int step = s_intent.patrol == TAPESTRY_BSE_PATROL_CW ? 3 : 1;

    if (new_tile || s_act.patrol_corner < 0) {
        float best = INFINITY;
        for (int i = 0; i < 4; i++) {
            p = patrol_place(centre, c, s, k_cx[i] * ix, k_cy[i] * iy);
            float d = hypotf(own.x - p.x, own.y - p.y);
            if (d < best) {
                best                = d;
                s_act.patrol_corner = i;
            }
        }
    }
    int k = s_act.patrol_corner;
    p = patrol_place(centre, c, s, k_cx[k] * ix, k_cy[k] * iy);
    if (hypotf(own.x - p.x, own.y - p.y) <= eps) {
        k = (k + step) % 4;
        s_act.patrol_corner = k;
        p = patrol_place(centre, c, s, k_cx[k] * ix, k_cy[k] * iy);
    }
    return p;
}

/*
 * Capture the EXCHANGE snapshot: participant stations frozen at this
 * instant, own → destination arc parameters about the centroid.
 * Requires at least one fresh peer (N >= 2).  Returns true on success.
 *
 * Each element captures independently from its own world model; the
 * snapshots differ by at most one gossip interval of peer motion, which
 * the achievement epsilon absorbs.  Frozen targets — never live-chasing.
 */
static bool exchange_capture(const world_model_t *wm, const scr_state_t *scr)
{
    element_id_t        ids[MAX_ELEMENTS];
    position_t pos[MAX_ELEMENTS];
    int                 own_rank;

    int n = collect_participants(wm, scr, ids, pos, &own_rank);
    if (n < 2 || own_rank < 0) {
        return false;
    }

    uint8_t shift = s_intent.slot_shift != 0u ? s_intent.slot_shift : 1u;
    int     dest  = (own_rank + (int)shift) % n;

    /* Centroid's z averages same as x/y (kept for reference/logging), but
     * the arc's ANGULAR decomposition below stays projected onto the XY
     * plane — a "circle" swap is a planar concept; full spherical rotation
     * is a separate design question, not attempted here.
     *
     * z is NOT part of what's exchanged: this element's own z stays
     * exactly what it already is for the whole maneuver — EXCHANGE only
     * ever reassigns x/y stations. This matters beyond "keep the math
     * simple": if elements ARE separated in altitude some other way, that
     * is a real safety margin during a horizontal crossing, especially
     * with direct_path's beeline. Making z track the destination
     * STATION's altitude would walk two elements
     * through each other's altitude mid-swap, at the exact moment their
     * horizontal separation is also smallest — eroding the margin exactly
     * when it matters most. ex_dest.z is overwritten with this element's
     * OWN z below (not pos[dest].z, the peer's) so every z-comparison
     * against ex_dest (achievement, occupied-destination) is against
     * where this element will actually end up, not where its swap
     * partner currently is. */
    float cx = 0.0f, cy = 0.0f, cz = 0.0f;
    for (int i = 0; i < n; i++) {
        cx += pos[i].x;
        cy += pos[i].y;
        cz += pos[i].z;
    }
    cx /= (float)n;
    cy /= (float)n;
    cz /= (float)n;

    position_t own = pos[own_rank];

    s_act.ex_centroid.x = cx;
    s_act.ex_centroid.y = cy;
    s_act.ex_centroid.z = cz;
    s_act.ex_dest       = pos[dest];
    s_act.ex_dest.z     = own.z;   /* z is not exchanged — see comment above */
    s_act.ex_theta0     = atan2f(own.y - cy, own.x - cx);
    s_act.ex_r0         = sqrtf((own.x - cx) * (own.x - cx)
                            + (own.y - cy) * (own.y - cy));
    s_act.ex_r1         = sqrtf((s_act.ex_dest.x - cx) * (s_act.ex_dest.x - cx)
                            + (s_act.ex_dest.y - cy) * (s_act.ex_dest.y - cy));

    /* CCW angular travel to the destination station, in (0, 2π].  All
     * elements rotate the same direction, so pairwise angular offsets —
     * and therefore separation — are preserved throughout the maneuver. */
    float theta1 = atan2f(s_act.ex_dest.y - cy, s_act.ex_dest.x - cx);
    float dtheta = theta1 - s_act.ex_theta0;
    while (dtheta <= 0.0f) {
        dtheta += 2.0f * BSE_PI;
    }
    /* Degenerate: destination is own station (shift ≡ 0 mod N, or
     * coincident snapshot points) — no travel. */
    if (dest == own_rank) {
        dtheta = 0.0f;
    }
    /* Direct path: skip the arc entirely — the commanded target is the
     * destination from the first tick (see the intent field's comment for
     * when that is safe).  dtheta = 0 also makes the achievement gate
     * active immediately, which is correct here: with a stationary
     * target, "within eps, sustained" measures real arrival. */
    if (s_intent.direct_path) {
        dtheta = 0.0f;
    }

    s_act.ex_dtheta   = dtheta;
    s_act.ex_progress = 0.0f;
    s_act.ex_captured = true;
    return true;
}

/* Advance the arc by one tick and return the commanded target. */
static position_t exchange_arc_target(void)
{
    s_act.ex_progress += TAPESTRY_BSE_EXCHANGE_OMEGA_RADPS
                     * ((float)WM_CYCLE_MS * 0.001f);

    if (s_act.ex_dtheta <= 0.0f || s_act.ex_progress >= s_act.ex_dtheta) {
        return s_act.ex_dest;   /* arc complete — exact snapshot station */
    }

    float frac  = s_act.ex_progress / s_act.ex_dtheta;
    float theta = s_act.ex_theta0 + s_act.ex_progress;
    float r     = s_act.ex_r0 + (s_act.ex_r1 - s_act.ex_r0) * frac;

    position_t t;
    t.x = s_act.ex_centroid.x + r * cosf(theta);
    t.y = s_act.ex_centroid.y + r * sinf(theta);
    t.z = s_act.ex_dest.z;   /* own z, held constant — see exchange_capture() */
    return t;
}

/* ── API ──────────────────────────────────────────────────────────────────── */

/* Shared by bse_init(), bse_submit_intent(), and bse_preempt_intent() — a
 * fresh intent always starts with a clean activation. */
static void reset_activation(void)
{
    s_act.achieved         = false;
    s_goal_pt_valid        = false;
    s_act.achieve_accum_ms = 0;
    s_act.hold_captured    = false;
    s_act.ex_captured      = false;
    s_act.move_captured    = false;
    s_act.anchor_locked           = false;
    s_act.anchor_candidate_valid  = false;
    s_act.landmark_locked          = false;
    s_act.landmark_candidate_valid = false;
    s_act.spin_theta              = 0.0f;
    s_act.patrol_slot             = -1;
    s_act.patrol_count            = 0;
    s_act.patrol_corner           = -1;
    s_act.patrol_pt_valid         = false;
    s_act.patrol_rng              = 0u;
}

/*
 * Snapshot whatever goal point the intent about to be displaced was
 * ticked against, for the incoming intent's HOLD case (bse_tick()) to
 * optionally inherit — see that switch case and bse.h's HOLD doc for the
 * full rationale. Called from bse_submit_intent()/bse_preempt_intent(),
 * in both cases BEFORE reset_activation() clears s_goal_pt_valid/s_act,
 * and before s_intent/s_directive are overwritten — so this always reads
 * the OUTGOING intent's own just-computed tick state, never the
 * incoming one's.
 *
 * Deliberately requires s_act.achieved, not just s_goal_pt_valid: a goal
 * point that was merely being tracked (arc in progress, timeout pending)
 * is not a place the body has actually settled near, and inheriting it
 * would snap HOLD to a point nowhere close to the element's real
 * position — only an ACHIEVED goal (within achieve_eps, sustained
 * achieve_hold_ms) is close enough that inheriting it is "un-rounding" a
 * small residual error rather than commanding a fresh traverse.
 */
static void snapshot_prev_goal(void)
{
    s_prev_goal_valid = s_goal_pt_valid && s_act.achieved &&
                        s_directive.type == TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT;
    s_prev_goal_pt    = s_goal_pt;
}

void bse_init(element_id_t self_id)
{
    s_self_id = self_id;
    memset(&s_intent,    0, sizeof(s_intent));
    memset(&s_directive, 0, sizeof(s_directive));
    s_intent.type    = TAPESTRY_BSE_INTENT_IDLE;
    s_directive.type = TAPESTRY_BSE_DIRECTIVE_IDLE;
    s_parked_depth   = 0;
    s_track_scope    = 0;
    s_prev_goal_valid = false;   /* no outgoing intent yet to inherit from */

    reset_activation();
}

int bse_submit_intent(const tapestry_bse_intent_t *intent)
{
    if (intent == NULL) {
        return -1;
    }
    snapshot_prev_goal();
    s_intent = *intent;
    reset_activation();

    /* An ordinary submit always fully discards — including anything
     * bse_preempt_intent() had parked.  Only bse_preempt_intent()/
     * bse_resume_intent() grow/shrink the parked stack; this is the
     * "hard reset to exactly this one intent" path (see choreo.c's
     * terminate_hard(), which relies on this to drop a parked goal on an
     * ordinary new submission even if a preemption happens to be active). */
    s_parked_depth = 0;

    /* An IDLE intent (quiescence) takes effect immediately, not at the next
     * tick — choreo_terminate() submits it and then stops ticking the BSE,
     * so waiting for a tick would leave the previous directive latched. */
    if (s_intent.type == TAPESTRY_BSE_INTENT_IDLE) {
        s_directive.type = TAPESTRY_BSE_DIRECTIVE_IDLE;
    }
    return 0;
}

int bse_preempt_intent(const tapestry_bse_intent_t *intent)
{
    if (intent == NULL) {
        return -1;
    }
    if (s_parked_depth >= BSE_MAX_PREEMPT_DEPTH) {
        return -1;   /* stack full */
    }
    snapshot_prev_goal();
    s_parked_intent[s_parked_depth] = s_intent;
    s_parked_act[s_parked_depth]    = s_act;
    s_parked_depth++;

    s_intent = *intent;
    reset_activation();

    if (s_intent.type == TAPESTRY_BSE_INTENT_IDLE) {
        s_directive.type = TAPESTRY_BSE_DIRECTIVE_IDLE;
    }
    return 0;
}

int bse_resume_intent(void)
{
    if (s_parked_depth <= 0) {
        return -1;   /* nothing parked */
    }
    s_parked_depth--;
    s_intent = s_parked_intent[s_parked_depth];
    s_act    = s_parked_act[s_parked_depth];

    /* Tick-scoped goal point was never saved (see the preemption-stack
     * comment above) — invalidate rather than leave it referencing the
     * intent that was active a moment ago. bse_tick() recomputes it fresh
     * on the next tick either way. */
    s_goal_pt_valid = false;

    /* Likewise s_prev_goal_valid: it was last set by whichever intent
     * preempted this one, describing THAT transition, not this resume —
     * a resumed (not-yet-captured) HOLD must not inherit a goal point
     * left over from an unrelated preemption elsewhere in the stack. */
    s_prev_goal_valid = false;
    return 0;
}

bool bse_has_parked_intent(void)
{
    return s_parked_depth > 0;
}

void bse_tick(const world_model_t *wm, const scr_state_t *scr)
{
    s_goal_pt_valid = false;
    s_anchor_lost   = false;

    switch (s_intent.type) {

    case TAPESTRY_BSE_INTENT_IDLE:
        s_directive.type = TAPESTRY_BSE_DIRECTIVE_IDLE;
        break;

    case TAPESTRY_BSE_INTENT_HOLD: {
        /* Coordinate-free: the station is normally wherever the element is
         * when the goal activates — captured once, then actively station-
         * kept. EXCEPTION (bse.h's HOLD doc, bse_submit_intent()'s
         * snapshot_prev_goal()): if the intent HOLD replaced just achieved
         * a MOVE_TO_POINT goal, inherit THAT goal point instead of live
         * position — "hold the station you were sent to," not "hold
         * wherever you coasted to." Skips own_position() entirely in that
         * case: the prior achievement already required a fresh self-entry
         * on this very tick (bse_goal_achieved() reads it), so there is
         * nothing to guard against. s_prev_goal_valid is consumed
         * (cleared) here so it can't outlive this one activation. */
        if (!s_act.hold_captured) {
            if (s_prev_goal_valid) {
                s_act.hold_station  = s_prev_goal_pt;
                s_act.hold_captured = true;
                s_prev_goal_valid   = false;
            } else {
                position_t own;
                if (!own_position(wm, &own)) {
                    s_directive.type = TAPESTRY_BSE_DIRECTIVE_HOLD;
                    break;
                }
                s_act.hold_station  = own;
                s_act.hold_captured = true;
            }
        }
        s_directive.type   = TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT;
        s_directive.target = s_act.hold_station;
        s_goal_pt          = s_act.hold_station;
        s_goal_pt_valid    = true;
        break;
    }

    case TAPESTRY_BSE_INTENT_EXCHANGE: {
        if (!s_act.ex_captured && !exchange_capture(wm, scr)) {
            /* No fresh peer visible — cannot know whose station to take.
             * Hold and retry the capture next tick. */
            s_directive.type = TAPESTRY_BSE_DIRECTIVE_HOLD;
            break;
        }
        s_directive.type   = TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT;
        s_directive.target = exchange_arc_target();
        /* Achievement is measured against the DESTINATION station, and only
         * once the arc itself has completed — otherwise a body tracking the
         * arc perfectly "achieves" while still up to eps short of the
         * station, and settles offset from it. */
        s_goal_pt          = s_act.ex_dest;
        s_goal_pt_valid    = (s_act.ex_dtheta <= 0.0f
                              || s_act.ex_progress >= s_act.ex_dtheta);

        /* Occupied destination (see the OCCUPIED_M/STANDOFF_M rationale in
         * bse.h): hold a standoff point on the approach line and defer
         * achievement while a fresh peer still sits on the station.
         *
         * direct_path only.  The arc already preserves separation by
         * construction (shared rotation direction, radius interpolated
         * from the snapshot — see exchange_arc_target()), so it never
         * beelines into an occupied station in the first place.  Applying
         * this unconditionally broke that guarantee: on a symmetric swap
         * the peer starts exactly at this element's destination, the
         * standoff fires on tick 1, and the commanded target gets pulled
         * off the arc toward the centroid — collapsing separation instead
         * of preserving it.  Caught by
         * choreo_script_test_swap_script_end_to_end (arc-mode script). */
        if (s_intent.direct_path) {
            bool occupied = false;
            for (int i = 0; i < MAX_ELEMENTS; i++) {
                const wm_entry_t *e = &wm->entries[i];
                if (!e->is_active || e->is_self || e->is_stale) {
                    continue;
                }
                float dx = e->state.position.x - s_act.ex_dest.x;
                float dy = e->state.position.y - s_act.ex_dest.y;
                float dz = e->state.position.z - s_act.ex_dest.z;
                if (sqrtf(dx * dx + dy * dy + dz * dz)
                        < TAPESTRY_BSE_EXCHANGE_OCCUPIED_M) {
                    occupied = true;
                    break;
                }
            }
            if (occupied) {
                position_t own;
                if (own_position(wm, &own)) {
                    float dx = own.x - s_act.ex_dest.x;
                    float dy = own.y - s_act.ex_dest.y;
                    float dz = own.z - s_act.ex_dest.z;
                    float d  = sqrtf(dx * dx + dy * dy + dz * dz);
                    if (d > 1e-3f) {
                        s_directive.target.x = s_act.ex_dest.x
                            + dx / d * TAPESTRY_BSE_EXCHANGE_STANDOFF_M;
                        s_directive.target.y = s_act.ex_dest.y
                            + dy / d * TAPESTRY_BSE_EXCHANGE_STANDOFF_M;
                        s_directive.target.z = s_act.ex_dest.z
                            + dz / d * TAPESTRY_BSE_EXCHANGE_STANDOFF_M;
                    }
                }
                s_goal_pt_valid = false;
            }
        }
        break;
    }

    case TAPESTRY_BSE_INTENT_FORM: {
        /*
         * Task decomposition (L6): map FORM intent onto a per-element vertex
         * — the one form_assign_slot() gives this element.
         *
         * L5 still owns the QUORUM GATE: task_slot/swarm_size are valid only
         * when quorum >= DEGRADED (scr.h) — swarm_size == 0 otherwise, which
         * yields HOLD exactly as before.  Callers must scr_tick() before
         * bse_tick() for that gate to reflect the current wm.
         *
         * rank/count themselves come from collect_participants(), NOT from
         * scr_get_task_slot()/scr_get_swarm_size() as they did through wire
         * v5: L5 knows nothing about tracks (§7), so a peer running a
         * DIFFERENT track — e.g. one that has migrated to its own
         * track and is holding — still claimed a
         * vertex, leaving an empty slot in the shape (a 4-slot ring with
         * one robot missing, instead of an even 3-slot ring).
         * collect_participants() applies the SAME trust/freshness/
         * departure filters scr_tick() uses to build its candidate set (see
         * its own comment) plus the track filter, and s_track_scope is 0
         * for every peer on a script with no tracks, so this yields
         * identical rank/count to L5's for every existing untracked caller.
         */
        element_id_t part_ids[MAX_ELEMENTS];
        position_t   part_pos[MAX_ELEMENTS];
        int rank  = -1;
        int count = 0;
        if (scr_get_swarm_size(scr) != 0) {
            count = collect_participants(wm, scr, part_ids, part_pos, &rank);
        }
        if (count == 0 || rank < 0) {
            s_directive.type = TAPESTRY_BSE_DIRECTIVE_HOLD;
            break;
        }

        /* Frame resolution (bse.h §5) — eff_target replaces every use of
         * intent.target below; ABSOLUTE (default) makes eff_target ==
         * intent.target exactly, so this is a no-op for every existing
         * caller. */
        position_t eff_target;
        if (!resolve_effective_target(wm, scr, &eff_target)) {
            s_directive.type = TAPESTRY_BSE_DIRECTIVE_HOLD;
            break;
        }

        /* Motion (bse.h §6): SPIN rotates the shape about the frame
         * origin at spin_rate_radps.  Achievement generalizes unchanged —
         * s_goal_pt is tick-scoped and simply tracks the rotating vertex. */
        float theta = s_intent.rotation_rad;   /* orientation (bse.h) */
        if (s_intent.motion == TAPESTRY_BSE_MOTION_SPIN) {
            s_act.spin_theta += s_intent.spin_rate_radps
                               * ((float)WM_CYCLE_MS * 0.001f);
            theta += s_act.spin_theta;
        }
        float c = cosf(theta);
        float s = sinf(theta);

        /* Every slot, rotated and placed about eff_target, then slid
         * inside the form bounds (if set) — all slots are needed to pick
         * this element's own. */
        position_t slot[MAX_ELEMENTS];
        for (int k = 0; k < count; k++) {
            float ox, oy;
            form_slot_offset(k, count, &ox, &oy);
            slot[k].x = eff_target.x + ox * c - oy * s;
            slot[k].y = eff_target.y + ox * s + oy * c;
            slot[k].z = eff_target.z;   /* shapes are planar — z is the frame origin's */
        }
        if (s_form_bounds_set) {
            form_fit_axis(slot, count, 0, s_form_min_x, s_form_max_x);
            form_fit_axis(slot, count, 1, s_form_min_y, s_form_max_y);
        }

        int        mine = form_assign_slot(part_pos, slot, count, rank);
        position_t tgt  = slot[mine];

        if (s_intent.motion == TAPESTRY_BSE_MOTION_PATROL &&
            s_intent.shape == TAPESTRY_BSE_SHAPE_TILES) {
            /* Patrol the tile instead of holding its centre. Never
             * achieved: no goal point (bse.h). */
            float ox, oy, hx, hy;
            tiles_cell(mine, count, &ox, &oy, &hx, &hy);
            s_directive.type   = TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT;
            s_directive.target = patrol_target(tgt, c, s, hx, hy, mine, count,
                                               part_pos[rank]);
            s_goal_pt_valid    = false;
            break;
        }

        s_directive.type   = TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT;
        s_directive.target = tgt;
        s_goal_pt           = s_directive.target;
        s_goal_pt_valid     = true;
        break;
    }

    case TAPESTRY_BSE_INTENT_MOVE: {
        /*
         * Offset-preserving translation: "move" is
         * shape + drift, not collapse-to-point.  On activation, snapshot
         * this element's own offset from the participant centroid; every
         * tick after that the commanded point is intent.target displaced
         * by that same offset, so the formation's relative geometry is
         * preserved while its centroid travels to intent.target.  A solo
         * element has offset (0,0) — MOVE degenerates to CONVERGE, which
         * is correct: there is no formation to preserve.
         */
        if (!s_act.move_captured) {
            element_id_t        ids[MAX_ELEMENTS];
            position_t pos[MAX_ELEMENTS];
            int                 rank;
            int count = collect_participants(wm, scr, ids, pos, &rank);
            if (rank < 0 || count == 0) {
                s_directive.type = TAPESTRY_BSE_DIRECTIVE_HOLD;
                break;
            }
            float cx = 0.0f, cy = 0.0f, cz = 0.0f;
            for (int i = 0; i < count; i++) {
                cx += pos[i].x;
                cy += pos[i].y;
                cz += pos[i].z;
            }
            cx /= (float)count;
            cy /= (float)count;
            cz /= (float)count;
            s_act.move_offset.x = pos[rank].x - cx;
            s_act.move_offset.y = pos[rank].y - cy;
            s_act.move_offset.z = pos[rank].z - cz;
            s_act.move_captured = true;
        }
        s_directive.type     = TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT;
        s_directive.target.x = s_intent.target.x + s_act.move_offset.x;
        s_directive.target.y = s_intent.target.y + s_act.move_offset.y;
        s_directive.target.z = s_intent.target.z + s_act.move_offset.z;
        s_goal_pt             = s_directive.target;
        s_goal_pt_valid       = true;
        break;
    }

    case TAPESTRY_BSE_INTENT_CONVERGE: {
        /* All elements gather at the identical point — deliberately
         * different from MOVE (see above), which preserves formation.
         * Frame resolution (bse.h §5): ABSOLUTE (default) makes eff_target
         * == intent.target exactly — no-op for every existing caller.
         * intent.motion is deliberately never read here — CONVERGE's
         * target IS the frame origin (zero offset from it), so "rotating
         * the offset" (bse.h §6) is a no-op; script_toml.py rejects
         * motion = "spin" on converge rather than silently accept a goal
         * that visibly does nothing. */
        position_t eff_target;
        if (!resolve_effective_target(wm, scr, &eff_target)) {
            s_directive.type = TAPESTRY_BSE_DIRECTIVE_HOLD;
            break;
        }
        s_directive.type   = TAPESTRY_BSE_DIRECTIVE_MOVE_TO_POINT;
        s_directive.target = eff_target;
        s_goal_pt          = eff_target;
        s_goal_pt_valid    = true;
        break;
    }

    case TAPESTRY_BSE_INTENT_DISPERSE:
        s_directive.type     = TAPESTRY_BSE_DIRECTIVE_MAINTAIN_SPRING;
        s_directive.spring_k = 5.0f;
        s_directive.spacing  = s_intent.radius > 0.0f ? s_intent.radius : 30.0f;
        break;

    default:
        s_directive.type = TAPESTRY_BSE_DIRECTIVE_IDLE;
        break;
    }

    /* ── Feedback controller (minimal): achievement predicate ───────────── */

    if (s_intent.type == TAPESTRY_BSE_INTENT_HOLD && s_act.hold_captured) {
        /* Staying is the goal — trivially achieved; duration governs. */
        s_act.achieved = true;
    } else if (s_intent.type == TAPESTRY_BSE_INTENT_DISPERSE) {
        /* DISPERSE has no single goal point — achievement is "spread out",
         * measured as this element's nearest fresh trusted peer being at
         * least spacing (less eps slack) away, sustained for the hold
         * duration.  Vacuously achieved with no peer visible (nothing to
         * disperse from), matching choreo_collective_achieved()'s solo
         * convention. Without this, bse_goal_achieved() was permanently
         * false for DISPERSE, and a script step with
         * advance_on_achieved=true and no timeout would never advance.
         *
         * Real 3D distance (mirrors formation.c's own position_distance()):
         * this is safety-relevant spacing math, so the z fold-in follows
         * csm.h's position_distance() convention rather than diverging from
         * it — see that function's comment for what folding z in costs on a
         * platform that staggers altitude per element. */
        float    eps  = s_intent.achieve_eps > 0.0f
                        ? s_intent.achieve_eps
                        : TAPESTRY_BSE_ACHIEVE_EPS_DEFAULT;
        uint32_t hold = s_intent.achieve_hold_ms > 0u
                        ? s_intent.achieve_hold_ms
                        : TAPESTRY_BSE_ACHIEVE_HOLD_MS_DEFAULT;

        position_t own;
        if (own_position(wm, &own)) {
            float min_dist  = -1.0f;
            for (int i = 0; i < MAX_ELEMENTS; i++) {
                const wm_entry_t *e = &wm->entries[i];
                if (e->is_self || !e->is_active || e->is_stale ||
                    !scr_peer_is_trusted(scr, e->state.id)) {
                    continue;
                }
                float dx = e->state.position.x - own.x;
                float dy = e->state.position.y - own.y;
                float dz = e->state.position.z - own.z;
                float d  = sqrtf(dx * dx + dy * dy + dz * dz);
                if (min_dist < 0.0f || d < min_dist) {
                    min_dist = d;
                }
            }
            bool spread = min_dist < 0.0f
                          || min_dist >= (s_directive.spacing - eps);
            if (spread) {
                s_act.achieve_accum_ms += WM_CYCLE_MS;
            } else {
                s_act.achieve_accum_ms = 0;
            }
            s_act.achieved = s_act.achieve_accum_ms >= hold;
        }
    } else if (s_goal_pt_valid) {
        float    eps  = s_intent.achieve_eps > 0.0f
                        ? s_intent.achieve_eps
                        : TAPESTRY_BSE_ACHIEVE_EPS_DEFAULT;
        uint32_t hold = s_intent.achieve_hold_ms > 0u
                        ? s_intent.achieve_hold_ms
                        : TAPESTRY_BSE_ACHIEVE_HOLD_MS_DEFAULT;

        position_t own;
        if (own_position(wm, &own)) {
            float dx = own.x - s_goal_pt.x;
            float dy = own.y - s_goal_pt.y;
            float dz = own.z - s_goal_pt.z;
            if (sqrtf(dx * dx + dy * dy + dz * dz) <= eps) {
                s_act.achieve_accum_ms += WM_CYCLE_MS;
            } else {
                s_act.achieve_accum_ms = 0;
            }
            s_act.achieved = s_act.achieve_accum_ms >= hold;
        }
    } else {
        s_act.achieve_accum_ms = 0;
        s_act.achieved         = false;
    }
}

const tapestry_bse_directive_t *bse_get_directive(void)
{
    return &s_directive;
}

bool bse_goal_achieved(void)
{
    return s_act.achieved;
}

bool bse_anchor_lost(void)
{
    return s_anchor_lost;
}

void bse_set_track_scope(uint8_t track)
{
    s_track_scope = track;
}

void bse_set_form_bounds(float min_x, float min_y, float max_x, float max_y)
{
    s_form_bounds_set = min_x <= max_x && min_y <= max_y;
    s_form_min_x = min_x;
    s_form_min_y = min_y;
    s_form_max_x = max_x;
    s_form_max_y = max_y;
}
