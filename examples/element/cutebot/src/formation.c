/*
 * formation.c — Cutebot dead-reckoning, grid/junction correction and the
 * position display. Tracking, discovery and the status LED are shared:
 * examples/element/ground/ground.c.
 */

#include "formation.h"

#include <math.h>
#include <zephyr/display/mb_display.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(formation, LOG_LEVEL_DBG);

#define M_PI_F      3.14159265f


/* ── Odometry ─────────────────────────────────────────────────────────────── */

void demo_odometry_init(demo_odometry_t *odo, float x, float y)
{
    odo->x       = x;
    odo->y       = y;
    odo->heading = 0.0f;
}

void demo_odometry_update(demo_odometry_t *odo,
                           float speed_norm, float rate_norm,
                           uint32_t dt_ms)
{
    float dt       = (float)dt_ms * 0.001f;
    float v_center = speed_norm * DEMO_MAX_SPEED;   /* logical units/s */
    float omega    = rate_norm  * DEMO_MAX_OMEGA;   /* rad/s           */

    odo->heading += omega * dt;

    /* Normalize to (-π, π] */
    while (odo->heading >  M_PI_F) { odo->heading -= 2.0f * M_PI_F; }
    while (odo->heading < -M_PI_F) { odo->heading += 2.0f * M_PI_F; }

    odo->x += v_center * cosf(odo->heading) * dt;
    odo->y += v_center * sinf(odo->heading) * dt;

    /* Clamp the STORED ESTIMATE to world bounds — this keeps the number
     * gossiped to peers sane, nothing more. It does NOT stop the robot:
     * speed_cmd/rate_cmd are computed independently (demo_track_target)
     * from whatever force this tick's estimate and target produce, and
     * this clamp cannot see or influence that. If
     * the commanded force still points outward when the estimate pins
     * here, the estimate stops advancing while the real robot keeps
     * driving — see ground_arena_fence() (element/ground), the actual command-
     * level guard against that. */
    if (odo->x < 0.0f)      { odo->x = 0.0f; }
    if (odo->x > WORLD_SIZE) { odo->x = WORLD_SIZE; }
    if (odo->y < 0.0f)      { odo->y = 0.0f; }
    if (odo->y > WORLD_SIZE) { odo->y = WORLD_SIZE; }
}

/* ── Grid-based drift correction ──────────────────────────────────────────── */

void demo_grid_correct(demo_odometry_t *odo, bool crossed)
{
    if (!crossed) {
        return;
    }

    float ac = fabsf(cosf(odo->heading));
    float as = fabsf(sinf(odo->heading));

    if (ac < DEMO_GRID_AXIS_COS_MIN && as < DEMO_GRID_AXIS_COS_MIN) {
        /* Too close to a 45-degree heading to know whether this was a
         * row or column crossing — skip rather than guess wrong. */
        return;
    }

    if (ac >= as) {
        /* Moving mostly along x: the line just crossed runs along y
         * (constant x) — correct x. */
        odo->x = roundf(odo->x / DEMO_SQUARE_UNITS) * DEMO_SQUARE_UNITS;
    } else {
        odo->y = roundf(odo->y / DEMO_SQUARE_UNITS) * DEMO_SQUARE_UNITS;
    }
}

/* ── Grid-based heading correction (see formation.h's doc) ───────────────── */

float demo_grid_heading_correct(demo_odometry_t *odo, float speed_norm,
                                 bool left_entered, uint32_t left_entry_ms,
                                 bool right_entered, uint32_t right_entry_ms)
{
    if (!left_entered || !right_entered) {
        /* Need both sensors' edges from the SAME poll to form a pair —
         * see the header doc for why this is deliberately stateless.
         * Only log when at least ONE side fired (a real, if incomplete,
         * event) — logging every tick neither sensor sees anything would
         * be pure per-tick noise at LOG_INF, unlike the rare cases below. */
        if (left_entered || right_entered) {
            LOG_INF("heading correct: SKIP unpaired entry (L=%d R=%d)",
                    (int)left_entered, (int)right_entered);
        }
        return 0.0f;
    }

    float ac = fabsf(cosf(odo->heading));
    float as = fabsf(sinf(odo->heading));
    if (ac < DEMO_GRID_AXIS_COS_MIN && as < DEMO_GRID_AXIS_COS_MIN) {
        LOG_INF("heading correct: SKIP off-axis heading=%.1f deg",
                (double)(odo->heading * (180.0f / M_PI_F)));
        return 0.0f;   /* same diagonal-ambiguity gate as demo_grid_correct() */
    }

    int32_t dt_ms = (int32_t)(right_entry_ms - left_entry_ms);
    if (dt_ms > (int32_t)DEMO_HEADING_MAX_PAIR_MS ||
        dt_ms < -(int32_t)DEMO_HEADING_MAX_PAIR_MS) {
        LOG_INF("heading correct: SKIP pair too far apart dt=%d ms (max %u)",
                (int)dt_ms, (unsigned)DEMO_HEADING_MAX_PAIR_MS);
        return 0.0f;   /* too far apart to plausibly be the same crossing */
    }

    float v = fabsf(speed_norm) * DEMO_MAX_SPEED;   /* logical units/s */
    if (v < 0.01f) {
        LOG_INF("heading correct: SKIP not moving (speed_norm=%.3f)",
                (double)speed_norm);
        return 0.0f;   /* not moving — no distance to convert the delta into */
    }

    float dt_s        = (float)dt_ms * 0.001f;
    float heading_err = -(v * dt_s) / DEMO_LINE_SENSOR_SEPARATION;

    if (fabsf(heading_err) > DEMO_HEADING_MAX_CORRECTION_RAD) {
        LOG_INF("heading correct: SKIP implausible err=%.1f deg (dt=%d ms v=%.2f)",
                (double)(heading_err * (180.0f / M_PI_F)), (int)dt_ms, (double)v);
        return 0.0f;   /* implausible for a real crossing — likely a mispair */
    }

    /* Full re-anchor to (nearest cardinal axis) + measured error, not an
     * incremental nudge to whatever odo->heading currently is — see the
     * header doc for why. */
    float nearest_axis = roundf(odo->heading / (M_PI_F * 0.5f)) * (M_PI_F * 0.5f);
    odo->heading = nearest_axis + heading_err;

    while (odo->heading >  M_PI_F) { odo->heading -= 2.0f * M_PI_F; }
    while (odo->heading < -M_PI_F) { odo->heading += 2.0f * M_PI_F; }

    /* LOG_INF, not LOG_DBG: this fires only on an actual paired crossing
     * (sparse, not per-tick noise like formation.c's other LOG_DBG
     * traces), and being visible at the default log level is the whole
     * point on a bench test verifying this correction's sign — see
     * formation.h's doc. Degrees, not radians, so a bench test doesn't
     * need mental radian math to read the sign/magnitude. */
    LOG_INF("heading correct: R-L dt=%d ms v=%.2f units/s err=%.1f deg "
            "-> heading=%.1f deg (was axis %.1f deg)",
            (int)dt_ms, (double)v,
            (double)(heading_err * (180.0f / M_PI_F)),
            (double)(odo->heading * (180.0f / M_PI_F)),
            (double)(nearest_axis * (180.0f / M_PI_F)));

    return heading_err;
}

/* ── Junction-based drift correction (Cutebot Pro, see formation.h) ──────── */

demo_junction_type_t demo_junction_correct(demo_odometry_t *odo, uint8_t line_state)
{
    int bits = __builtin_popcount((unsigned int)(line_state & 0x0Fu));

    demo_junction_type_t type;
    if (bits == 4) {
        type = DEMO_JUNCTION_CROSSROADS;
    } else if (bits == 3) {
        type = DEMO_JUNCTION_T;
    } else {
        return DEMO_JUNCTION_NONE;
    }

    /* A junction (3 or 4 lit channels) pins BOTH axes at once, unlike a
     * single-line crossing (demo_grid_correct(), one axis, heading-gated) —
     * snap both unconditionally. No axis-selection-by-heading needed here:
     * a real intersection is a real intersection regardless of which way
     * the robot happens to be facing when it crosses one. */
    odo->x = roundf(odo->x / DEMO_SQUARE_UNITS) * DEMO_SQUARE_UNITS;
    odo->y = roundf(odo->y / DEMO_SQUARE_UNITS) * DEMO_SQUARE_UNITS;

    LOG_INF("junction correct: state=0x%X (%s) -> snapped to (%.1f,%.1f)",
            (unsigned)line_state,
            (type == DEMO_JUNCTION_CROSSROADS) ? "crossroads" : "T-junction",
            (double)odo->x, (double)odo->y);

    return type;
}

/* ── Position display (micro:bit 5×5 matrix) ─────────────────────────────── */

void demo_display_position(const demo_odometry_t *odo)
{
    /* 100-unit world → 5 cells of 20 units each. */
    int col     = 4 - (int)(odo->x / 20.0f);
    int led_row = 4 - (int)(odo->y / 20.0f);

    if (col     < 0) { col     = 0; } else if (col     > 4) { col     = 4; }
    if (led_row < 0) { led_row = 0; } else if (led_row > 4) { led_row = 4; }

    static int last_col = -1;
    static int last_row = -1;
    if (col == last_col && led_row == last_row) {
        return;
    }
    last_col = col;
    last_row = led_row;

    struct mb_image img = {0};
    img.row[led_row] = (uint8_t)(0x10u >> col);  /* bit4=col0 … bit0=col4 */

    struct mb_display *disp = mb_display_get();
    mb_display_image(disp, MB_DISPLAY_MODE_SINGLE, SYS_FOREVER_MS, &img, 1);
}
