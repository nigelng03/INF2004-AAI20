#include "controller.h"
#include <math.h>
#include <stdio.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "barcode.h"
#include "code39.h"
#include "config.h"
#include "faults.h"
#include "frame.h"
#include "imu.h"
#include "line.h"
#include "motion.h"
#include "motion_calc.h"
#include "scanner.h"
#include "storage.h"
#include "telemetry.h"
#include "ui.h"

static QueueHandle_t g_events;              /* controller_event_t.raw, 16 deep */
static volatile uint32_t g_status;          /* controller_status_t, this task writes */

/* Controller-private state (only this task touches it). */
static struct {
    vehicle_state_t state;
    stop_reason_t reason;
    nav_cmd_t pending;
    uint8_t last_barcode;                   /* Code 39 index, 63 = none */
    uint8_t last_hump_mm;
    bool obstacle_paused;
    bool crossing;
    bool remote_stop, remote_start;
    float crossing_from, crossing_clear_from;
    bool crossing_clearing;
    float last_error;
    uint32_t lost_since_ms;
    int32_t lost_l0, lost_r0;               /* encoder counts when the line was lost */
    int8_t search_dir;                      /* +1 = sweep left first, -1 = right first */
    bool search_back;                       /* false: first side, true: other side */
    float speed_scale;                      /* remote SPEED command, 1.0 = tuned speed */
} c;

static uint32_t now_ms(void) {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* ---------------------------------------------------------------- events */
bool controller_post_event(controller_event_t e) {
    return g_events && xQueueSend(g_events, &e.raw, 0) == pdTRUE;
}

bool controller_post_event_from_isr(controller_event_t e) {
    BaseType_t woken = pdFALSE;
    bool ok = g_events && xQueueSendFromISR(g_events, &e.raw, &woken) == pdTRUE;
    portYIELD_FROM_ISR(woken);
    return ok;
}

controller_status_t controller_get_status(void) {
    controller_status_t s;
    s.raw = packed_read(&g_status);
    return s;
}

static void publish_status(void) {
    controller_status_t s = { .raw = 0 };
    s.f.state = c.state;
    s.f.stop_reason = c.reason;
    s.f.pending_nav = c.pending;
    s.f.last_barcode = c.last_barcode;
    s.f.last_hump_mm = c.last_hump_mm;
    s.f.obstacle_pause = c.obstacle_paused;
    s.f.crossing_hold = c.crossing;
    packed_publish(&g_status, s.raw);
}

/* ---------------------------------------------------------------- helpers */
static void set_state(vehicle_state_t s, stop_reason_t reason) {
    if (s != c.state) {
        printf("STATE %d -> %d (reason %d)\n", c.state, s, reason);
        c.state = s;
        c.reason = reason;
        telemetry_notify_state();
    }
}

static bool abort_requested(void) {
    return ui_any_pressed() || c.remote_stop;
}

/* Line-following speeds were tuned at TUNED_AT_MM_PER_COUNT; keep the same
 * wheel encoder rates whatever the calibrated mm-per-count is. */
static float tuned(float v) {
    float mpc, tw;
    motion_get_calibration(&mpc, &tw);
    return v * mpc / TUNED_AT_MM_PER_COUNT * c.speed_scale;
}

static void stop(stop_reason_t reason) {
    motion_stop();
    set_state(STATE_STOPPED, reason);
    while (ui_any_pressed()) vTaskDelay(pdMS_TO_TICKS(10));    /* swallow the press */
    ui_button_update(BUTTON_GO);
    ui_button_update(BUTTON_CAL);
    c.remote_stop = false;
    ui_show(UI_RED);
    ui_beep(1, 500, 800);
}

static void end_crossing(void) {
    c.crossing = false;
    c.crossing_clearing = false;
    c.last_error = 0.0f;
    line_request_reset();
}

static void save_calibrations(void) {
    stored_calibration_t s;
    line_get_calibration(&s.line);
    motion_get_calibration(&s.mm_per_count, &s.track_width_mm);
    s.motion_calibrated = motion_is_calibrated();
    if (!storage_save(&s)) printf("flash save failed\n");
}

/* ---------------------------------------------------------------- IDLE actions */
static void calibrate_line(void) {
    set_state(STATE_CALIBRATING, STOP_NONE);
    ui_show(UI_BLUE);
    ui_beep(2, 100, 2000);
    line_calib_t cal;
    line_calib_begin(&cal);
    for (uint32_t t = 0; t < LINE_CALIB_MS; t += 10) {
        uint16_t raw[3];
        line_read_raw(raw);
        line_calib_feed(&cal, raw);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    bool ok = line_calib_finish(&cal);
    printf("line calibration %s lo %u %u %u hi %u %u %u outer_ok %d\n", ok ? "OK" : "FAILED",
           cal.lo[0], cal.lo[1], cal.lo[2], cal.hi[0], cal.hi[1], cal.hi[2], cal.outer_ok);
    if (ok) {
        line_apply_calibration(&cal);
        save_calibrations();
        ui_show(UI_GREEN);
        ui_beep(1, 500, 2500);
        if (!cal.outer_ok) ui_beep(2, 60, 900);
    } else {
        ui_show(UI_RED);
        ui_beep(3, 150, 600);
    }
    vTaskDelay(pdMS_TO_TICKS(800));
    set_state(STATE_IDLE, STOP_NONE);
}

static uint16_t steady_ping(void) {
    uint16_t r[7];
    uint8_t n = 0;
    for (int i = 0; i < 7; i++) {
        uint16_t d = scanner_ping_cm(150);
        if (d != DISTANCE_NONE_CM) r[n++] = d;
        vTaskDelay(pdMS_TO_TICKS(70));
    }
    if (!n) return DISTANCE_NONE_CM;
    for (uint8_t i = 1; i < n; i++)
        for (uint8_t j = i; j > 0 && r[j - 1] > r[j]; j--) {
            uint16_t t = r[j]; r[j] = r[j - 1]; r[j - 1] = t;
        }
    return r[n / 2];
}

static bool edge_black(void) {
    return line_get_status().f.edge >= 7;
}

/* Last motion-calibration result, kept in RAM so the USB console can show it
 * after the car is plugged back in (calibration is done without USB). */
static char g_cal_report[160] = "no motion calibration run since power-on";

const char *controller_calibration_report(void) {
    return g_cal_report;
}

/* Blink until GP20 or GP21 is tapped; returns which one. */
static button_id_t wait_go_or_cal(uint32_t rgb) {
    for (;;) {
        if (ui_button_pressed(BUTTON_GO) || ui_button_pressed(BUTTON_CAL)) {
            button_id_t b = ui_button_pressed(BUTTON_GO) ? BUTTON_GO : BUTTON_CAL;
            while (ui_any_pressed()) vTaskDelay(pdMS_TO_TICKS(20));
            ui_button_update(BUTTON_GO);
            ui_button_update(BUTTON_CAL);
            ui_show(UI_OFF);
            return b;
        }
        ui_blink(rgb, 250);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void calibrate_motion(void) {
    set_state(STATE_CALIBRATING, STOP_NONE);
    float old_mpc, track;
    motion_get_calibration(&old_mpc, &track);
    bool have_mpc = old_mpc != DEFAULT_MM_PER_COUNT;
    printf("MOTION CALIBRATION step 1: face a wall 40-150 cm away, press GP20"
           "%s\n", have_mpc ? " (or GP21 to keep the measured distance and skip to the spin)" : "");
    ui_beep(1, 100, 1500);
    button_id_t choice = wait_go_or_cal(UI_CYAN);
    ui_show(UI_BLUE);
    int32_t l0, r0, l1, r1;
    float mpc = 0.0f;
    int n = 0;
    if (choice == BUTTON_CAL && have_mpc) {
        mpc = old_mpc;
        n = snprintf(g_cal_report, sizeof g_cal_report, "distance: kept %.4f mm/count; ", (double)mpc);
        goto spin;
    }
    scanner_point(0);
    vTaskDelay(pdMS_TO_TICKS(500));
    uint16_t d0 = steady_ping();
    motion_get_counts(&l0, &r0);
    if (d0 != DISTANCE_NONE_CM && d0 >= 40) {
        motion_command(MOTION_SPEED, 100, 100);
        TickType_t start = xTaskGetTickCount();
        while (xTaskGetTickCount() - start < pdMS_TO_TICKS(10000)) {
            uint16_t d = scanner_ping_cm(150);
            if (d != DISTANCE_NONE_CM && d <= 25) break;
            vTaskDelay(pdMS_TO_TICKS(80));
        }
        motion_stop();
        vTaskDelay(pdMS_TO_TICKS(500));
        uint16_t d1 = steady_ping();
        motion_get_counts(&l1, &r1);
        float counts = (fabsf((float)(l1 - l0)) + fabsf((float)(r1 - r0))) * 0.5f;
        if (d1 != DISTANCE_NONE_CM) mpc = mm_per_count_from(d0, d1, counts, 15.0f);
        n = snprintf(g_cal_report, sizeof g_cal_report, "distance: wall %u -> %u cm over %.0f counts",
                     d0, d1, (double)counts);
    } else {
        n = snprintf(g_cal_report, sizeof g_cal_report, "distance: no wall 40-150 cm ahead (read %u)", d0);
    }
    printf("  %s\n", g_cal_report);
    if (mpc <= 0.0f) {
        snprintf(g_cal_report + n, sizeof g_cal_report - (size_t)n, " -> FAILED");
        ui_show(UI_RED);
        ui_beep(3, 150, 600);
        set_state(STATE_IDLE, STOP_NONE);
        return;
    }
    n += snprintf(g_cal_report + n, sizeof g_cal_report - (size_t)n, " = %.4f mm/count; ", (double)mpc);
    motion_set_calibration(mpc, track, motion_is_calibrated());
    save_calibrations();                                /* keep the distance result anyway */
    ui_beep(1, 400, 2500);

    printf("MOTION CALIBRATION step 2: car mid-way along a long straight line, press GP20\n");
    ui_beep(2, 100, 1500);
    ui_wait_go(UI_CYAN);
spin:
    ui_show(UI_BLUE);
    motion_set_calibration(mpc, track, false);          /* spin speed in real mm/s */
    run_tracker_t rt;
    run_tracker_init(&rt);
    motion_get_counts(&l0, &r0);
    float expected = 3.14159265f * DEFAULT_TRACK_WIDTH_MM / 2.0f / mpc;
    motion_command(MOTION_SPEED, -80, 80);
    TickType_t start = xTaskGetTickCount();
    while (xTaskGetTickCount() - start < pdMS_TO_TICKS(15000)) {
        motion_get_counts(&l1, &r1);
        float moved = (fabsf((float)(l1 - l0)) + fabsf((float)(r1 - r0))) * 0.5f;
        if (run_tracker_add(&rt, moved, edge_black(), 3) >= 2 || moved > 2.5f * expected) break;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    motion_stop();
    motion_get_counts(&l1, &r1);
    float spun = (fabsf((float)(l1 - l0)) + fabsf((float)(r1 - r0))) * 0.5f;
    float width = rt.found >= 2 ? track_width_from(rt.mids[1] - rt.mids[0], mpc) : 0.0f;
    bool ok = width >= 60.0f && width <= 250.0f;
    snprintf(g_cal_report + n, sizeof g_cal_report - (size_t)n,
             "spin: saw the line %u time(s) (need 2), spun %.0f counts (~%.0f deg), width %.1f mm -> %s",
             rt.found, (double)spun, (double)(spun * 180.0f / expected), (double)width,
             ok ? "OK" : "FAILED");
    printf("  %s\n", g_cal_report);
    motion_set_calibration(mpc, ok ? width : track, ok);
    save_calibrations();
    ui_show(ok ? UI_GREEN : UI_RED);
    if (ok) ui_beep(1, 900, 2500); else ui_beep(3, 150, 600);
    vTaskDelay(pdMS_TO_TICKS(1000));
    set_state(STATE_IDLE, STOP_NONE);
}

static void motor_check(void) {
    for (int w = 0; w < 2; w++) {
        ui_show(w ? UI_BLUE : UI_RED);
        ui_beep(1, 100, 2000);
        int32_t l0, r0, l1, r1;
        motion_get_counts(&l0, &r0);
        motion_command(MOTION_DUTY, w ? 0 : 60, w ? 60 : 0);
        vTaskDelay(pdMS_TO_TICKS(1000));
        motion_stop();
        motion_get_counts(&l1, &r1);
        printf("motor check %s: encoder change L %ld R %ld\n", w ? "right" : "left",
               (long)(l1 - l0), (long)(r1 - r0));
        vTaskDelay(pdMS_TO_TICKS(800));
    }
    ui_show(UI_OFF);
}

static void start(void) {
    ui_show(UI_GREEN);
    ui_beep(3, 120, 1800);
    imu_request_zero();                         /* the car is still during the countdown */
    vTaskDelay(pdMS_TO_TICKS(700));
    line_request_reset();
    c.pending = NAV_NONE;
    c.last_error = 0.0f;
    c.crossing = false;
    c.obstacle_paused = false;
    set_state(STATE_FOLLOW, STOP_NONE);
}

/* ---------------------------------------------------------------- events */
static void handle_junction(void) {
    nav_cmd_t action = c.pending ? c.pending : NAV_STRAIGHT;
    c.pending = NAV_NONE;
    if (action == NAV_LEFT || action == NAV_RIGHT) {
        motion_drive_distance(SENSOR_TO_AXLE_MM, BARCODE_SPEED_MM_S, abort_requested);
        motion_turn(action == NAV_LEFT ? 90.0f : -90.0f, 120.0f, abort_requested);
        end_crossing();
    }
}

static void handle_event(controller_event_t e) {
    telemetry_forward_event(e);
    switch (e.f.type) {
    case EVT_BARCODE: {
        barcode_result_t r = { .raw = e.f.payload };
        if (!r.f.valid) break;
        c.last_barcode = (uint8_t)r.f.c0;
        printf("BARCODE '%c' -> nav %d\n", code39_char((uint8_t)r.f.c0), r.f.command);
        if (c.state != STATE_FOLLOW) break;
        if (r.f.command == NAV_STOP) {
            stop(STOP_BARCODE);
        } else if (r.f.command == NAV_UTURN) {
            motion_turn(180.0f, 120.0f, abort_requested);
            end_crossing();
        } else if (r.f.command != NAV_NONE) {
            c.pending = (nav_cmd_t)r.f.command;
        }
        break;
    }
    case EVT_HUMP: {
        hump_result_t h = { .raw = e.f.payload };
        c.last_hump_mm = (uint8_t)h.f.peak_mm;
        printf("HUMP peak %u mm, length %u mm, max pitch %u deg\n",
               h.f.peak_mm, h.f.length_4mm * 4u, h.f.max_pitch);
        ui_beep(2, 60, 3000);
        break;
    }
    case EVT_COLLISION:
        if (c.state == STATE_FOLLOW || c.state == STATE_LOST) stop(STOP_COLLISION);
        break;
    case EVT_JUNCTION:
        if (c.state == STATE_FOLLOW) handle_junction();
        break;
    case EVT_REMOTE_CMD: {
        command_t cmd = { .raw = (uint8_t)e.f.payload };
        if (cmd.f.cmd == RCMD_START) c.remote_start = true;
        else if (cmd.f.cmd == RCMD_STOP) c.remote_stop = true;
        else if (cmd.f.cmd == RCMD_SPEED) c.speed_scale = cmd.f.arg ? (float)(cmd.f.arg * 16u) / FOLLOW_SPEED_MM_S : 1.0f;
        else if (cmd.f.cmd == RCMD_NAV) c.pending = (nav_cmd_t)cmd.f.arg;
        break;
    }
    default:
        break;
    }
}

/* ---------------------------------------------------------------- states */
static void state_idle(button_event_t go, button_event_t cal) {
    line_calib_t lc;
    bool calibrated = line_get_calibration(&lc);
    ui_blink(calibrated ? UI_YELLOW : UI_RED, 400);
    if (cal == BTN_SHORT) {
        calibrate_line();
    } else if (cal == BTN_LONG) {
        calibrate_motion();
    } else if (go == BTN_LONG) {
        motor_check();
    } else if (go == BTN_SHORT || c.remote_start) {
        c.remote_start = false;
        if (calibrated) start();
        else ui_beep(3, 80, 600);
    }
}

static bool hold_through_crossing(line_status_t ls, float base) {
    float dist = motion_distance_mm();
    if (!c.crossing) {
        if (!ls.f.crossing) return false;
        c.crossing = true;
        c.crossing_clearing = false;
        c.crossing_from = dist;
    } else if (ls.f.crossing) {
        c.crossing_clearing = false;
    } else if (!c.crossing_clearing) {
        c.crossing_clearing = true;
        c.crossing_clear_from = dist;
    }
    if ((c.crossing_clearing && dist - c.crossing_clear_from >= JUNCTION_CLEAR_MM) ||
        dist - c.crossing_from >= CROSSING_MAX_MM) {
        end_crossing();
        return false;
    }
    motion_command(MOTION_SPEED, (int16_t)base, (int16_t)base);
    return true;
}

static void state_follow(void) {
    if (!c.obstacle_paused) ui_show(UI_GREEN);
    line_status_t ls = line_get_status();
    obstacle_status_t os = scanner_get_status();
    imu_status_t is = imu_get_status();

    if (os.f.blocked) {
        motion_stop();
        if (AVOID_ENABLED && motion_is_calibrated()) {
            set_state(STATE_AVOID, STOP_NONE);
            return;
        }
        if (!c.obstacle_paused) {
            c.obstacle_paused = true;
            ui_show(UI_PURPLE);
            ui_beep(1, 150, 1200);
        }
        return;                                         /* wait until clear */
    }
    if (c.obstacle_paused) {
        c.obstacle_paused = false;
        ui_show(UI_GREEN);
    }
    if (ls.f.off_track && !is.f.on_ramp) {
        stop(STOP_OFF_TRACK);
        return;
    }
    motion_status_t ms = motion_get_status();
    if (ms.f.left_stall || ms.f.right_stall) {
        stop(STOP_STALL);
        return;
    }
    float base = tuned(barcode_busy() ? BARCODE_SPEED_MM_S : FOLLOW_SPEED_MM_S);
    if (is.f.on_ramp) base *= RAMP_SPEED_FACTOR;      /* more time to straighten up */
    if (hold_through_crossing(ls, base)) return;
    if (ls.f.lost) {
        c.lost_since_ms = now_ms();
        motion_get_counts(&c.lost_l0, &c.lost_r0);
        c.search_dir = ls.f.last_side ? 1 : -1;
        c.search_back = false;
        set_state(STATE_LOST, STOP_NONE);
        return;
    }
    float raw = line_status_error(ls);
    float error = c.last_error + STEER_FILTER * (raw - c.last_error);
    float mag = fabsf(error);
    base *= 1.0f - CORNER_SLOWDOWN * mag;              /* slow down in corners */
    /* Gentle near the centre (straights stay calm), much stronger when the line is
     * far off-centre (corners): KP2 x error x |error| grows with the square. */
    float corr = tuned(STEER_KP * error + STEER_KP2 * error * mag +
                       STEER_KD * (error - c.last_error));
    float limit = STEER_MAX_FRAC * base;
    if (corr > limit) corr = limit;
    if (corr < -limit) corr = -limit;
    c.last_error = error;
    motion_command(MOTION_SPEED, (int16_t)(base - corr), (int16_t)(base + corr));
}

static void state_lost(void) {
    ui_show(UI_CYAN);
    line_status_t ls = line_get_status();
    if (ls.f.off_track && !imu_get_status().f.on_ramp) {
        stop(STOP_OFF_TRACK);
        return;
    }
    if (ls.f.edge >= 7 || ls.f.center >= 7) {
        line_request_reset();
        c.last_error = 0.0f;
        set_state(STATE_FOLLOW, STOP_NONE);
        return;
    }
    /* Bounded sweep: up to SEARCH_MAX_DEG toward where the line was last seen, then
     * back through the start to SEARCH_MAX_DEG on the other side, then give up.
     * (An open-ended spin could find the line facing backwards: a U-turn.) */
    int32_t l, r;
    float mpc, tw;
    motion_get_counts(&l, &r);
    motion_get_calibration(&mpc, &tw);
    float rot_deg = ((float)(r - c.lost_r0) - (float)(l - c.lost_l0)) * mpc / tw * 57.29578f;
    float toward = rot_deg * (float)c.search_dir;          /* degrees toward the first side */
    if (!c.search_back && toward >= SEARCH_MAX_DEG) {
        c.search_back = true;
    } else if (c.search_back && -toward >= SEARCH_MAX_DEG) {
        stop(STOP_LINE_LOST);
        return;
    }
    if (now_ms() - c.lost_since_ms > 3 * LOST_TIMEOUT_MS) {  /* safety net */
        stop(STOP_LINE_LOST);
        return;
    }
    float dir = (float)c.search_dir * (c.search_back ? -1.0f : 1.0f);
    float turn = tuned(SEARCH_SPEED_MM_S) * dir;
    motion_command(MOTION_SPEED, (int16_t)-turn, (int16_t)turn);   /* + = spin left */
}

static void state_avoid(void) {
    ui_show(UI_PURPLE);
    int16_t le = 0, re = 0;
    obstacle_profile_t p = scanner_scan(&le, &re);
    printf("OBSTACLE profile valid %u dist %u cm width %u cm side %s\n", p.f.valid,
           p.f.distance_cm, p.f.width_cm, p.f.side_left ? "left" : "right");
    if (!p.f.valid) {
        set_state(STATE_FOLLOW, STOP_NONE);
        return;
    }
    if (scanner_bypass(&p, le, re, abort_requested)) {
        end_crossing();
        set_state(STATE_FOLLOW, STOP_NONE);
    } else {
        stop(STOP_BYPASS_FAILED);
    }
}

/* ---------------------------------------------------------------- task */
static void controller_task(void *arg) {
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
        button_event_t go = ui_button_update(BUTTON_GO);
        button_event_t cal = ui_button_update(BUTTON_CAL);
        uint32_t raw;
        while (xQueueReceive(g_events, &raw, 0) == pdTRUE) {
            controller_event_t e = { .raw = raw };
            handle_event(e);
        }
        bool driving = c.state == STATE_FOLLOW || c.state == STATE_LOST;
        if (driving && abort_requested()) {
            stop(STOP_USER);
        } else {
            switch (c.state) {
            case STATE_IDLE:    state_idle(go, cal); break;
            case STATE_FOLLOW:  state_follow(); break;
            case STATE_LOST:    state_lost(); break;
            case STATE_AVOID:   state_avoid(); break;
            case STATE_STOPPED:
                if (go || cal || c.remote_start) {
                    c.remote_start = false;
                    set_state(STATE_IDLE, STOP_NONE);
                }
                break;
            default: break;
            }
        }
        publish_status();
        /* After a long blocking action (calibration, scan, turn) restart the period
         * instead of letting vTaskDelayUntil "catch up" with a burst of loops. */
        if (xTaskGetTickCount() - last_wake > pdMS_TO_TICKS(CONTROL_PERIOD_MS)) {
            last_wake = xTaskGetTickCount();
        }
    }
}

void controller_init(void) {
    g_events = xQueueCreate(16, sizeof(uint32_t));
    configASSERT(g_events);
    c.state = STATE_IDLE;
    c.last_barcode = CODE39_NO_SYMBOL;
    c.speed_scale = 1.0f;
    stored_calibration_t s;
    if (storage_load(&s)) {
        line_apply_calibration(&s.line);
        motion_set_calibration(s.mm_per_count, s.track_width_mm, s.motion_calibrated);
        printf("calibration loaded from flash (motion calibrated %d)\n", s.motion_calibrated);
    }
}

void controller_start_task(void) {
    BaseType_t ok = xTaskCreate(controller_task, "control", 2048, NULL, PRIO_CONTROLLER, NULL);
    configASSERT(ok == pdPASS);
}
