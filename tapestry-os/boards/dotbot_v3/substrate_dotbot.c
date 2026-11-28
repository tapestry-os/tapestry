/*
 * substrate_dotbot.c — see substrate_dotbot.h.
 *
 * The 10 ms background mirrors DotBot-firmware's sandbox dotbot app
 * (apps-sandbox/dotbot/main.c, 1.26.0): encoders, the LH2 fix when due
 * (after swarmit_keep_alive(), which runs the solve and feeds the
 * watchdog), floor lines, db_control_tick(), motors, and the advertisement
 * the PyDotBot dashboard shows.
 */

#include "substrate_dotbot.h"

#include <math.h>
#include <nrf.h>
#include <string.h>

#include "board.h"
#include "board_config.h"
#include "dotbot_control.h"
#include "motors.h"
#include "protocol.h"
#include "qdec.h"
#include "rgbled_pwm.h"
#include "wheel_control.h"

#include "dotbot_platform.h"
#include "swarmit.h"

#include <zephyr/kernel.h>

#define QDEC_LEFT  0
#define QDEC_RIGHT 1
#define DEG        (180.0f / (float)M_PI)

#define IDENTIFY_FLASH_MS      250
#define IDENTIFY_GAP_MS        250
#define IDENTIFY_REP_PAUSE_MS 1500
#define IDENTIFY_REPEATS         4

static db_control_t s_control;
static uint8_t      s_radio[DB_CONTROL_ADVERTISEMENT_BYTES];
static uint16_t     s_battery_mv;

static const db_rgbled_pwm_conf_t s_rgbled_conf = {
    .pwm  = 1,
    .pins = {
        { .port = DB_RGB_LED_PWM_RED_PORT,   .pin = DB_RGB_LED_PWM_RED_PIN },
        { .port = DB_RGB_LED_PWM_GREEN_PORT, .pin = DB_RGB_LED_PWM_GREEN_PIN },
        { .port = DB_RGB_LED_PWM_BLUE_PORT,  .pin = DB_RGB_LED_PWM_BLUE_PIN },
    },
};
static const qdec_conf_t s_qdec_left  = { .pin_a = &db_qdec_left_a_pin,  .pin_b = &db_qdec_left_b_pin };
static const qdec_conf_t s_qdec_right = { .pin_a = &db_qdec_right_a_pin, .pin_b = &db_qdec_right_b_pin };

/* ── 10 ms background: the control core ─────────────────────────────────── */

/* Counts times DOTBOT_ODOM_SCALE, the fraction carried to the next tick so
 * none is lost to rounding. */
static float s_frac_l, s_frac_r;
static float s_odom_scale = DOTBOT_ODOM_SCALE;
static int32_t scale_counts(int32_t counts, float *frac)
{
    float   exact = (float)counts * s_odom_scale + *frac;
    int32_t whole = (int32_t)lroundf(exact);
    *frac = exact - (float)whole;
    return whole;
}

static volatile uint32_t s_lh2_isr;
static uint32_t s_lh2_keepalive, s_lh2_fixes, s_lh2_last_seq;
static uint32_t s_lh2_fix_x, s_lh2_fix_y, s_lh2_fix_ms;
static bool     s_lh2_have_fix;

void dotbot_substrate_lh2_isr(void)
{
    s_lh2_isr++;
    swarmit_localization_handle_isr();
}

void dotbot_substrate_lh2_stats(dotbot_lh2_stats_t *out)
{
    out->isr        = s_lh2_isr;
    out->keepalive  = s_lh2_keepalive;
    out->fixes      = s_lh2_fixes;
    out->fix_x      = s_lh2_fix_x;
    out->fix_y      = s_lh2_fix_y;
    out->fix_age_ms = s_lh2_have_fix ? k_uptime_get_32() - s_lh2_fix_ms : UINT32_MAX;
}

static void read_position(db_control_input_t *in)
{
    swarmit_position_t solve = { 0 };
    in->fix_sequence = swarmit_localization_get_fix(&solve);
    in->fix_x        = solve.x;
    in->fix_y        = solve.y;
    if (in->fix_sequence != s_lh2_last_seq) {
        s_lh2_last_seq = in->fix_sequence;
        s_lh2_fixes++;
        s_lh2_fix_x    = solve.x;
        s_lh2_fix_y    = solve.y;
        s_lh2_fix_ms   = k_uptime_get_32();
        s_lh2_have_fix = true;
    }

    db_lh2_floor_line_t lines[DB_CONTROL_LINES_MAX];
    uint8_t n = swarmit_localization_get_lines(lines, DB_CONTROL_LINES_MAX);
    db_control_lines(&s_control, lines, n);
}

static void advertise(void)
{
    db_control_set_min_tx_interval(&s_control, swarmit_get_min_tx_interval_us());
    swarmit_get_battery_level(&s_battery_mv);
    size_t len = db_control_advertisement(&s_control, s_battery_mv, s_radio);
    swarmit_send_raw_data(s_radio, (uint8_t)len);
}

static void control_tick(uint32_t elapsed)
{
    /* Every 10 ms tick, not only when a fix is due (every 100 ms): it runs
     * SwarmIT's LH2 processing, which drains a 10-capture ring buffer. */
    swarmit_keep_alive();       /* runs the LH2 solve, feeds the watchdog */
    s_lh2_keepalive++;

    db_control_input_t in = {
        .fix_sequence  = s_control.fix_sequence,
        .elapsed_ticks = elapsed,
    };
    uint32_t dbl_l, dbl_r;
    int32_t acc_l = db_qdec_read_and_clear_dbl(QDEC_LEFT, &dbl_l);
    int32_t acc_r = db_qdec_read_and_clear_dbl(QDEC_RIGHT, &dbl_r);
    in.counts_left  = scale_counts(db_wheel_control_counts(acc_l, dbl_l), &s_frac_l);
    in.counts_right = scale_counts(db_wheel_control_counts(acc_r, dbl_r), &s_frac_r);
    if (db_control_fix_due(&s_control, elapsed)) {
        read_position(&in);
    }

    db_control_output_t out;
    db_control_tick(&s_control, &in, &out);
    if (out.write) {
        db_motors_set_pwm_brake(out.pwm_left, out.pwm_right, out.brake_left, out.brake_right);
    }
    if (out.advertise) {
        advertise();
    }
}

/* ── substrate.h ─────────────────────────────────────────────────────────── */

int substrate_init(void)
{
    db_board_init();
    db_rgbled_pwm_init(&s_rgbled_conf);
    db_motors_init();
    db_qdec_init(QDEC_LEFT, &s_qdec_left, NULL, NULL);
    db_qdec_init(QDEC_RIGHT, &s_qdec_right, NULL, NULL);
    db_control_init(&s_control, &db_control_default_conf);
    db_control_set_min_tx_interval(&s_control, swarmit_get_min_tx_interval_us());
    dotbot_platform_set_background(control_tick);
    return 0;
}

static void wheel_velocity(float left_mm_s, float right_mm_s)
{
    uint8_t packet[1 + sizeof(protocol_wheel_velocity_command_t)];
    protocol_wheel_velocity_command_t cmd = {
        .left_mm_s  = (int16_t)lroundf(left_mm_s),
        .right_mm_s = (int16_t)lroundf(right_mm_s),
    };
    packet[0] = DB_PROTOCOL_CMD_WHEEL_VELOCITY;
    memcpy(&packet[1], &cmd, sizeof(cmd));
    db_control_rx(&s_control, packet, sizeof(packet));
}

void substrate_move(const substrate_twist_t *twist)
{
    float v = twist->linear.x  * DOTBOT_V_MAX_MM_S;    /* mm/s */
    float w = twist->angular.z * DOTBOT_W_MAX_RAD_S;   /* rad/s, + = left turn */
    float half = 0.5f * w * (float)DOTBOT_TRACK_MM;
    wheel_velocity(v - half, v + half);                /* + turn: right faster */
}

/* One LED channel at a time, and dim: two or more channels flood SPIM4 with
 * LH2 interrupts (electrical), and white or red+green light reaching the LH2
 * photodiode stops fixes for good (optical; taping the LED cured it).
 * Single channels up to 40 leave LH2 untouched. */
void substrate_set_signal(substrate_signal_t signal)
{
#ifdef DOTBOT_LED_OFF
    signal = SUBSTRATE_SIGNAL_NONE;   /* LED dark (CMake DOTBOT_LED_OFF) */
#endif
    switch (signal) {
    case SUBSTRATE_SIGNAL_IDLE:     db_rgbled_pwm_set_color(0, 0, 16);    break;
    case SUBSTRATE_SIGNAL_ACTIVE:   db_rgbled_pwm_set_color(0, 40, 0);    break;
    case SUBSTRATE_SIGNAL_DEGRADED: db_rgbled_pwm_set_color(0, 0, 40);    break;
    case SUBSTRATE_SIGNAL_FAILED:   db_rgbled_pwm_set_color(40, 0, 0);    break;
    case SUBSTRATE_SIGNAL_NONE:
    default:                        db_rgbled_pwm_set_color(0, 0, 0);     break;
    }
}

void substrate_set_power(substrate_power_state_t state)
{
    if (state != SUBSTRATE_POWER_ACTIVE) {
        wheel_velocity(0.0f, 0.0f);
    }
}

void substrate_identify(uint8_t ordinal)
{
#ifdef DOTBOT_LED_OFF
    (void)ordinal;
    return;
#endif
    for (int rep = 0; rep < IDENTIFY_REPEATS; rep++) {
        for (int flash = 0; flash <= ordinal; flash++) {
            db_rgbled_pwm_set_color(0, 40, 0);   /* one channel: see above */
            k_msleep(IDENTIFY_FLASH_MS);
            db_rgbled_pwm_set_color(0, 0, 0);
            k_msleep(IDENTIFY_GAP_MS);
        }
        k_msleep(IDENTIFY_REP_PAUSE_MS);
    }
}

int substrate_sense(substrate_sensor_t type, float *out)
{
    if (type == SUBSTRATE_SENSOR_BATTERY) {
        swarmit_get_battery_level(&s_battery_mv);
        *out = (float)s_battery_mv / 3000.0f;   /* supercap tops out near 3.0 V */
        return 0;
    }
    return -1;
}

void substrate_bond(void)    {}
void substrate_release(void) {}
void substrate_emit(void)    {}

/* ── DotBot extras ───────────────────────────────────────────────────────── */

void dotbot_substrate_pose(dotbot_pose_t *out)
{
    db_control_report_t r;
    db_control_report(&s_control, &r);
    out->x          = (r.axle_x_mm - DOTBOT_FIELD_X0_MM) / DOTBOT_MM_PER_UNIT;
    out->y          = (DOTBOT_FIELD_Y0_MM - r.axle_y_mm) / DOTBOT_MM_PER_UNIT;
    out->heading    = (-r.heading_deg - 90.0f) / DEG;   /* frames: substrate_dotbot.h */
    out->estimator  = r.estimator_status;
    out->tracking   = r.estimator_status == DB_POSE_ESTIMATOR_TRACKING;
    out->battery_mv = s_battery_mv;
}

void dotbot_substrate_set_odom_scale(float scale)
{
    s_odom_scale = scale;
}

void dotbot_substrate_seed(float x, float y, float heading)
{
    db_control_seed(&s_control,
                    x * DOTBOT_MM_PER_UNIT + DOTBOT_FIELD_X0_MM,
                    DOTBOT_FIELD_Y0_MM - y * DOTBOT_MM_PER_UNIT,
                    -heading * DEG - 90.0f);
}

bool dotbot_substrate_fix_fresh(void)
{
    return s_lh2_have_fix && k_uptime_get_32() - s_lh2_fix_ms < DOTBOT_FIX_STALE_MS;
}

float dotbot_substrate_fix_gap_mm(void)
{
    float ex, ey;
    if (!dotbot_substrate_fix_fresh() ||
        !db_pose_estimator_sensor(&s_control.estimator, &ex, &ey)) {
        return -1.0f;
    }
    return hypotf(ex - (float)s_lh2_fix_x, ey - (float)s_lh2_fix_y);
}

void dotbot_substrate_reseed(void)
{
    db_pose_estimator_init(&s_control.estimator, &db_control_default_conf.estimator);
}

bool dotbot_substrate_acquire_heading(uint32_t timeout_ms)
{
    dotbot_pose_t p;
    uint32_t start   = k_uptime_get_32();
    uint32_t spun_ms = 0;   /* turning time: the full turn counts only this */
    uint32_t seen_ms = 0;   /* how long fixes have kept arriving */
    for (;;) {
        uint32_t elapsed = k_uptime_get_32() - start;
        dotbot_substrate_pose(&p);
        if (p.tracking && spun_ms >= DOTBOT_ACQUIRE_TURN_MS) {
            wheel_velocity(0.0f, 0.0f);
            return true;
        }
        if (elapsed >= timeout_ms) {
            wheel_velocity(0.0f, 0.0f);
            return p.tracking;
        }
        seen_ms = dotbot_substrate_fix_fresh() ? seen_ms + 100u : 0u;
        if (seen_ms < DOTBOT_ACQUIRE_SETTLE_MS) {
            /* Held in the hand, being set down, or out of view: still. */
            wheel_velocity(0.0f, 0.0f);
        } else {
            /* Left turn in place. Re-sent every 100 ms, well inside the
             * 520 ms deadman. */
            wheel_velocity(-(float)DOTBOT_ACQUIRE_SPIN_MM_S, (float)DOTBOT_ACQUIRE_SPIN_MM_S);
            spun_ms += 100u;
        }
        k_msleep(100);
    }
}
