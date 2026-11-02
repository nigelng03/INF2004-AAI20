/*
 * console.c - USB serial diagnostics (lowest priority, never touches actuators).
 *   s  status snapshot: every packed record, faults, calibration
 *   r  raw IR ADC values (12-bit)
 *   h  help
 */
#include "console.h"
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include "code39.h"
#include "controller.h"
#include "faults.h"
#include "imu.h"
#include "line.h"
#include "motion.h"
#include "scanner.h"
#include "storage.h"

static const char *STATE_NAMES[] = {"IDLE", "CALIBRATING", "FOLLOW", "LOST", "AVOID", "STOPPED"};
static const char *FAULT_NAMES[] = {"MOTOR_STALL", "ENCODER", "IMU", "NO_ECHO",
                                    "WIFI_LOST", "MQTT_LOST", "LINE_LOST", "OFF_TRACK"};

static void print_status(void) {
    controller_status_t cs = controller_get_status();
    motion_status_t ms = motion_get_status();
    line_status_t ls = line_get_status();
    obstacle_status_t os = scanner_get_status();
    imu_status_t is = imu_get_status();
    fault_mask_t f = faults_get();
    int32_t l, r;
    float mpc, tw;
    line_calib_t lc;
    motion_get_counts(&l, &r);
    motion_get_calibration(&mpc, &tw);
    bool line_cal = line_get_calibration(&lc);

    printf("STATUS state=%s stop_reason=%u pending_nav=%u last_barcode=%c last_hump=%umm\n",
           cs.f.state < 6 ? STATE_NAMES[cs.f.state] : "?", cs.f.stop_reason, cs.f.pending_nav,
           cs.f.last_barcode < CODE39_SYMBOLS ? code39_char((uint8_t)cs.f.last_barcode) : '-',
           cs.f.last_hump_mm);
    printf("  faults=0x%02x", f);
    for (int i = 0; i < 8; i++) if (f & (1u << i)) printf(" %s", FAULT_NAMES[i]);
    printf("\n  motion: L %d R %d mm/s, counts L %ld R %ld, stall %u/%u, mm/count %.4f track %.1f mm calibrated %u\n",
           (int)ms.f.left_mm_s, (int)ms.f.right_mm_s, (long)l, (long)r,
           ms.f.left_stall, ms.f.right_stall, (double)mpc, (double)tw, motion_is_calibrated());
    printf("  line: edge %u center %u outer %u (0-15) error %d lost %u crossing %u off_track %u calibrated %u\n",
           ls.f.edge, ls.f.center, ls.f.outer, (int)ls.f.error, ls.f.lost, ls.f.crossing,
           ls.f.off_track, line_cal);
    printf("  obstacle: %u cm%s blocked %u\n", os.f.distance_cm,
           os.f.distance_cm == DISTANCE_NONE_CM ? " (none)" : "", os.f.blocked);
    printf("  imu: available %u pitch %.1f deg yaw %d dps |a| %.2f g on_ramp %u\n",
           is.f.available, (double)is.f.pitch_half_deg / 2.0, (int)is.f.yaw_rate_dps,
           (double)is.f.accel_16th_g / 16.0, is.f.on_ramp);
    stored_calibration_t sc;
    bool stored = storage_load(&sc);
    printf("  flash: %s", stored ? "calibration stored" : "nothing stored");
    if (stored) printf(" (line calibrated %u, motion calibrated %u)", sc.line.calibrated, sc.motion_calibrated);
    printf("  uptime %lu s\n", (unsigned long)(xTaskGetTickCount() / configTICK_RATE_HZ));
    printf("  last motion calibration: %s\n", controller_calibration_report());
}

/* Save the current calibrations to flash (test that flash writes work). */
static void save_now(void) {
    stored_calibration_t s;
    line_get_calibration(&s.line);
    motion_get_calibration(&s.mm_per_count, &s.track_width_mm);
    s.motion_calibrated = motion_is_calibrated();
    printf("flash save %s\n", storage_save(&s) ? "OK" : "FAILED");
}

static void console_task(void *arg) {
    (void)arg;
    for (;;) {
        int c = getchar_timeout_us(0);
        if (c == 's') {
            print_status();
        } else if (c == 'r') {
            uint16_t raw[3];
            line_read_raw(raw);
            printf("RAW edge %u center %u outer %u\n", raw[0], raw[1], raw[2]);
        } else if (c == 'w') {
            save_now();
        } else if (c == 'h') {
            printf("console: s = status, r = raw IR values, w = save calibrations to flash\n");
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void console_start_task(void) {
    BaseType_t ok = xTaskCreate(console_task, "console", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);
    configASSERT(ok == pdPASS);
}
