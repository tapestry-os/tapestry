/*
 * odom_calibration.h — per-robot odometry scale, by device id (the address
 * `dotbot swarm status` shows). One image is flashed to every robot over the
 * air, so per-robot values live here, looked up at boot; robots not listed
 * use DOTBOT_ODOM_SCALE (1.0 unless the build sets it).
 *
 * Measure with bench.choreo.toml: scale = real travel / estimated travel
 * (tape-measure the straight leg, compare the robot's logged estimate).
 */
#ifndef TAPESTRY_DOTBOT_ODOM_CALIBRATION_H
#define TAPESTRY_DOTBOT_ODOM_CALIBRATION_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint64_t device_id;
    float    odom_scale;
} dotbot_odom_cal_t;

static const dotbot_odom_cal_t k_dotbot_odom_cal[] = {
    /* 2026-11-16 bench: 25.3 cm real for 22.9 cm estimated; heading error
     * 17-24 deg -> 3-6 deg, end position 9.5 -> 6.6 cm over ~85 cm. */
    { 0xAFAA808B9905E774ull, 1.10f },
};

static inline const dotbot_odom_cal_t *dotbot_odom_cal_lookup(uint64_t id)
{
    for (size_t i = 0; i < sizeof(k_dotbot_odom_cal) / sizeof(k_dotbot_odom_cal[0]); i++) {
        if (k_dotbot_odom_cal[i].device_id == id) {
            return &k_dotbot_odom_cal[i];
        }
    }
    return NULL;
}

#endif /* TAPESTRY_DOTBOT_ODOM_CALIBRATION_H */
