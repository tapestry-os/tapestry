/*
 * ground_config.h — tuning for the ground-element unit tests.
 *
 * The Cutebot's values (its src/ground_config.h and formation.h), written
 * out as numbers, so these tests exercise the same law the Cutebot runs.
 * Logs go to printk; GROUND_EVT also counts events for assertions.
 */

#ifndef TEST_GROUND_CONFIG_H
#define TEST_GROUND_CONFIG_H

#include <zephyr/sys/printk.h>

#define GROUND_TRACK_MAX_FORCE        40.0f
#define GROUND_TRACK_SLOW_RADIUS      9.47680f   /* 120 mm on the Cutebot board */
#define GROUND_TRACK_ARRIVE_EPS       1.97433f   /* 25 mm  */
#define GROUND_TRACK_MIN_SEP          25.2715f   /* 320 mm */
#define GROUND_TRACK_EMERGENCY_K      4.0f
#define GROUND_TRACK_STATIONARY_SEP   15.7947f   /* 200 mm */
#define GROUND_TRACK_STATIONARY_K     8.0f
#define GROUND_TRACK_REPEL_DEADBAND   5.0f
#define GROUND_FENCE_MARGIN           6.31787f   /* 80 mm  */
#define GROUND_TRACK_ROTATE_IN_PLACE_COS_MAX 0.5f

#define GROUND_FORCE_TO_SPEED  0.6f
#define GROUND_TURN_GAIN       12.0f
#define GROUND_TURN_SPACING    39.4867f          /* 500 mm */
#define GROUND_MIN_STICTION    22
#define GROUND_TWIST_MAX_SPEED 22.0f
#define GROUND_TWIST_MAX_TURN  15.0f
#define GROUND_TWIST_SCALE     100.0f

#define GROUND_DISCOVERY_CONFIRM_POLLS     2u
#define GROUND_DISCOVERY_BACKUP_HOLDOFF_MS 500u
#define GROUND_DISCOVERY_MIN_SPEED         0.02f
#define GROUND_SAFE_ZONE_MARGIN            10.0f

#define GROUND_QUORUM_MIN          1
#define GROUND_QUORUM_TARGET       1
#define GROUND_SCR_CAPS            (SCR_CAP_ACTUATOR | SCR_CAP_ABS_POSITION)
#define GROUND_FORM_BOUNDS_MARGIN  10.0f
#define GROUND_HAS_TARGET_SENSOR   1

/* Event counter the tests read (test main.c). */
extern unsigned test_evt_count;

#define GROUND_LOG_MODULE()
#define GROUND_ELEMENT_LOG_MODULE()
#define GROUND_LOG_DBG(...)    do { } while (0)
#define GROUND_LOG_INF(...)    do { printk(__VA_ARGS__); printk("\n"); } while (0)
#define GROUND_LOG_WRN(...)    GROUND_LOG_INF(__VA_ARGS__)
#define GROUND_LOG_ERR(...)    GROUND_LOG_INF(__VA_ARGS__)
#define GROUND_EVT(level, ...) do { test_evt_count++; GROUND_LOG_INF(__VA_ARGS__); } while (0)

#endif /* TEST_GROUND_CONFIG_H */
