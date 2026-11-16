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
 * Frames. Inria's estimator works in the LH2 site frame, mm, heading 0
 * facing +y and growing with (left - right) wheel travel. Tapestry works in
 * logical units [0, WORLD_SIZE], heading 0 facing +x and growing toward +y:
 *   x_units = (x_mm - DOTBOT_FIELD_X0_MM) / DOTBOT_MM_PER_UNIT   (same for y)
 *   heading = heading_inria + 90 deg
 * so a positive Tapestry turn rate drives the left wheel faster.
 */

#ifndef TAPESTRY_SUBSTRATE_DOTBOT_H
#define TAPESTRY_SUBSTRATE_DOTBOT_H

#include <stdbool.h>
#include <stdint.h>

#include <tapestry/substrate.h>

#include "geometry.h"   /* DotBot-libs: DB_TRACK_EFFECTIVE */

/* Field mapping; the defaults suit `dotbot config init --field 2m`. The
 * element's CMake sets DOTBOT_MM_PER_UNIT from DOTBOT_FIELD_MM. */
#ifndef DOTBOT_FIELD_X0_MM
#define DOTBOT_FIELD_X0_MM   0.0f
#endif
#ifndef DOTBOT_FIELD_Y0_MM
#define DOTBOT_FIELD_Y0_MM   0.0f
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

/* Heading acquisition: spin in place at this wheel speed. */
#ifndef DOTBOT_SPIN_MM_S
#define DOTBOT_SPIN_MM_S     60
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

/*
 * Turn in place until the estimator tracks (heading acquired: the
 * photodiode sits ahead of the axle, so the turn moves it through LH2
 * fixes), or until timeout_ms. Blocks (the background keeps running).
 * Returns true once tracking.
 */
bool dotbot_substrate_acquire_heading(uint32_t timeout_ms);

/*
 * Dead reckoning, no LH2: set the pose outright (logical units, Tapestry
 * heading). Inria's estimator then integrates the wheel encoders; without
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
