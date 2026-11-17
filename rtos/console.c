/** @file console.c
 *
 * @brief USB serial diagnostics (lowest priority, never touches actuators;
 * 't' only asks the controller, which owns the motors).
 *   s  status snapshot: every packed record, faults, calibration
 *   r  raw IR ADC values (12-bit)
 *   w  save the calibrations to flash (tests the flash write)
 *   b  the last barcode capture: thick bars found and the decode result
 *   d  the last barcode capture's readings (tools/console.py dump)
 *   t  barcode test drive: while IDLE the controller drives 35 cm
 *      straight ahead (no line needed) and stops; any button stops it.
 *      Without USB: press GP20 and GP21 together, then let go.
 *   o  obstacle scan test: while IDLE the controller sweeps the
 *      ultrasonic -45..+45 deg and prints every reading and the profile
 *      (no driving)
 *   v  servo test: 'v' then an angle and Enter (for example v-30), while
 *      IDLE the sensor turns there slowly (+ = left); limited to
 *      +-SERVO_LIMIT_DEG
 *   c  record the 3 IR sensors every 4 ms for 8 s and print the samples
 *      (tools/console.py capture saves them to a file)
 *   i  print the IMU tilt every 20 ms (pitch, roll, one-wheel lift) for up
 *      to 15 s; 'x' stops it early (tools/console.py imu saves them)
 *   j  the tilt recorded during the last test drive (6 s from its start;
 *      tools/console.py imulog saves it)
 *   h  help
 */

#include <inttypes.h>
#include <stdio.h>
#include "console.h"
#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include "barcode.h"
#include "code39.h"
#include "config.h"
#include "controller.h"
#include "faults.h"
#include "imu.h"
#include "line.h"
#include "motion.h"
#include "scanner.h"
#include "storage.h"

#define CONSOLE_POLL_MS     50u
#define CONSOLE_STACK_WORDS 1024u
#define HALF_DEGREES        2.0f
#define SIXTEENTHS          16.0f
#define DUMP_PER_LINE       16u
#define TENTHS              10.0f
#define TIME_BIN_MS         12.0f   /* barcode.c time fallback bin. */
#define CAPTURE_SAMPLES     2000u   /* 2000 x 4 ms = 8 s. */
#define CAPTURE_PERIOD_MS   4u
#define MAG_SAMPLES         300u    /* 300 x 50 ms = 15 s. */
#define MAG_PERIOD_MS       50u
#define MAG_AXES            3u
#define IMU_CAPTURE_SAMPLES 750u    /* 750 x 20 ms = 15 s at most. */
#define IMU_LOG_MAX         300u    /* imu.c's test drive recording. */
#define IMU_STOP_KEY        'x'
#define NUMBER_MAX_CHARS    5u
#define NUMBER_WAIT_US      300000u
#define DECIMAL             10
#define SERVO_OFFSET        128

static char const * const g_state_names[STATE_COUNT] =
{
    "IDLE", "CALIBRATING", "FOLLOW", "LOST", "AVOID", "STOPPED"
};
static char const * const g_fault_names[FAULT_BITS] =
{
    "MOTOR_STALL", "ENCODER", "IMU", "NO_ECHO",
    "WIFI_LOST", "MQTT_LOST", "LINE_LOST", "OFF_TRACK"
};

static uint32_t g_log_tilt[IMU_LOG_MAX];   /* Copy for 'j'. */
static int16_t  g_log_counts[IMU_LOG_MAX];

static void console_print_status(void);
static void console_save_now(void);
static void console_print_barcode(void);
static void console_dump_barcode(void);
static void console_capture(void);
static void console_print_mag(void);
static void console_capture_imu(void);
static void console_print_imu_row(uint32_t elapsed, packed_imu_tilt_t tilt,
                                  int32_t counts);
static void console_print_imu_log(void);
static int32_t console_read_number(void);
static void console_task(void * p_arg);

/* IR recording for 'c' (only the console task uses it). */
static uint16_t g_capture[CAPTURE_SAMPLES][LINE_LOGIC_SENSORS];
static uint16_t g_capture_ms[CAPTURE_SAMPLES];
static int16_t  g_capture_counts[CAPTURE_SAMPLES];  /* Wheel counts moved. */
static uint16_t g_bins[BARCODE_SCAN_MAX_BINS];      /* For 'b' and 'd'.    */

/*!
 * @brief Start the console task.
 */
void
console_start_task (void)
{
    BaseType_t result = xTaskCreate(console_task, "console",
                                    CONSOLE_STACK_WORDS, NULL, PRIO_CONSOLE,
                                    NULL);

    configASSERT(pdPASS == result);
}

/*!
 * @brief Print one status snapshot of every packed record.
 */
static void
console_print_status (void)
{
    packed_controller_status_t controller = controller_get_status();
    packed_motion_status_t     motion     = motion_get_status();
    packed_line_status_t       line       = line_get_status();
    packed_obstacle_status_t   obstacle   = scanner_get_status();
    packed_imu_status_t        imu        = imu_get_status();
    packed_fault_mask_t        faults     = faults_get();
    /* Bit-fields copied into uint32_t so they match the PRIu32 format. */
    uint32_t                   state      = controller.f.state;
    uint32_t                   reason     = controller.f.stop_reason;
    uint32_t                   pending    = controller.f.pending_nav;
    uint32_t                   barcode    = controller.f.last_barcode;
    uint32_t                   hump_mm    = controller.f.max_hump_mm;
    uint32_t                   stall_l    = motion.f.left_stall;
    uint32_t                   stall_r    = motion.f.right_stall;
    uint32_t                   edge       = line.f.edge;
    uint32_t                   center     = line.f.center;
    uint32_t                   outer      = line.f.outer;
    uint32_t                   lost       = line.f.lost;
    uint32_t                   crossing   = line.f.crossing;
    uint32_t                   off_track  = line.f.off_track;
    uint32_t                   distance   = obstacle.f.distance_cm;
    uint32_t                   blocked    = obstacle.f.blocked;
    uint32_t                   available  = imu.f.available;
    uint32_t                   on_ramp    = imu.f.on_ramp;
    float32_t                  pitch      = packed_sign_extend(
        imu.f.pitch_half_deg, IMU_PITCH_BITS) / HALF_DEGREES;
    float32_t                  accel      = imu.f.accel_16th_g / SIXTEENTHS;
    packed_imu_tilt_t          tilt       = imu_get_tilt();
    char                       symbol     = '-';
    storage_calibration_t      stored;
    line_logic_calib_t         line_cal;
    int32_t                    left;
    int32_t                    right;
    float32_t                  mm_per_count;
    float32_t                  track_mm;
    bool                       b_line_cal;
    bool                       b_stored;

    motion_get_counts(&left, &right);
    motion_get_calibration(&mm_per_count, &track_mm);
    b_line_cal = line_get_calibration(&line_cal);

    if (barcode < CODE39_SYMBOLS)
    {
        /* Cast: barcode is 0..43 here. */
        symbol = code39_char((uint8_t) barcode);
    }

    printf("STATUS state=%s stop_reason=%" PRIu32 " pending_nav=%" PRIu32
           " last_barcode=%c highest_hump=%" PRIu32 "mm\n",
           (state < STATE_COUNT) ? g_state_names[state] : "?", reason,
           pending, symbol, hump_mm);
    printf("  faults=0x%02x", faults);

    for (uint32_t bit = 0u; bit < FAULT_BITS; bit++)
    {
        if (0u != (faults & (1u << bit)))
        {
            printf(" %s", g_fault_names[bit]);
        }
    }

    printf("\n  motion: L %" PRId32 " R %" PRId32 " mm/s, counts L %" PRId32
           " R %" PRId32 ", stall %" PRIu32 "/%" PRIu32
           ", mm/count %.4f track %.1f mm calibrated %u\n",
           packed_sign_extend(motion.f.left_mm_s, SPEED_FIELD_BITS),
           packed_sign_extend(motion.f.right_mm_s, SPEED_FIELD_BITS),
           left, right, stall_l, stall_r, mm_per_count, track_mm,
           motion_is_calibrated() ? 1u : 0u);
    printf("  line: edge %" PRIu32 " center %" PRIu32 " outer %" PRIu32
           " (0-15) error %" PRId32 " lost %" PRIu32 " crossing %" PRIu32
           " off_track %" PRIu32 " calibrated %u\n",
           edge, center, outer, line_status_error_raw(line), lost,
           crossing, off_track, b_line_cal ? 1u : 0u);
    printf("  obstacle: %" PRIu32 " cm%s blocked %" PRIu32 "\n", distance,
           (DISTANCE_NONE_CM == distance) ? " (none)" : "", blocked);
    printf("  imu: available %" PRIu32 " pitch %.1f deg yaw %" PRId32
           " dps |a| %.2f g on_ramp %" PRIu32 "\n", available, pitch,
           packed_sign_extend(imu.f.yaw_rate_dps, IMU_YAW_BITS), accel,
           on_ramp);
    printf("  tilt: pitch %.1f roll %.1f deg, one-wheel lift %.1f mm"
           " (track %.1f mm, %s)\n",
           packed_sign_extend(tilt.f.pitch_10th_deg, IMU_TILT_BITS) / TENTHS,
           packed_sign_extend(tilt.f.roll_10th_deg, IMU_TILT_BITS) / TENTHS,
           tilt.f.lift_10th_mm / TENTHS,  /* lift: 0..511 tenths. */
           (HUMP_TRACK_MM > 0.0f) ? HUMP_TRACK_MM : track_mm,
           (HUMP_TRACK_MM > 0.0f) ? "HUMP_TRACK_MM in config.h"
           : (motion_is_calibrated() ? "measured by the motion calibration"
                                     : "DEFAULT, not measured"));
    b_stored = storage_load(&stored);
    printf("  flash: %s", b_stored ? "calibration stored" : "nothing stored");

    if (b_stored)
    {
        printf(" (line calibrated %u, motion calibrated %u)",
               stored.line.calibrated ? 1u : 0u,
               stored.motion_calibrated ? 1u : 0u);
    }

    printf("  uptime %" PRIu32 " s\n",
           xTaskGetTickCount() / configTICK_RATE_HZ);
    printf("  last motion calibration: %s\n",
           controller_calibration_report());
}

/*!
 * @brief Save the current calibrations to flash (tests that writes work).
 */
static void
console_save_now (void)
{
    storage_calibration_t stored;

    (void) line_get_calibration(&stored.line);
    motion_get_calibration(&stored.mm_per_count, &stored.track_width_mm);
    stored.motion_calibrated = motion_is_calibrated();
    printf("flash save %s\n", storage_save(&stored) ? "OK" : "FAILED");
}

/*!
 * @brief Print the last barcode capture: where the thick bars were and
 * what was decoded.
 */
static void
console_print_barcode (void)
{
    barcode_scan_result_t   scan;
    packed_barcode_result_t result;
    float32_t               mm_per_count;
    float32_t               track_width_mm;
    uint16_t                count = barcode_get_last(g_bins,
                                                     BARCODE_SCAN_MAX_BINS,
                                                     &scan, &result);
    bool                    b_time;
    float32_t               unit;

    motion_get_calibration(&mm_per_count, &track_width_mm);
    b_time = barcode_last_by_time();
    unit   = b_time ? TIME_BIN_MS : mm_per_count;

    if (0u == count)
    {
        printf("BARCODE nothing captured yet\n");
    }
    else
    {
        printf("BARCODE last capture: %" PRIu32 " %s, light %u dark %u, "
               "dark peaks %u\n",
               /* Cast: a whole number of mm or ms. */
               (uint32_t) (count * unit),
               b_time ? "ms (by time: the wheels did not turn)" : "mm",
               scan.lo, scan.hi, scan.strong_peaks);
        printf("  thick bars at %s:", b_time ? "ms" : "mm");

        for (uint32_t index = 0u; index < scan.bar_count; index++)
        {
            /* Cast: a bin position in mm or ms, whole number. */
            printf(" %" PRIu32, (uint32_t) (scan.bars[index] * unit));
        }

        printf("%s\n", (0u == scan.bar_count) ? " (did not find 6)" : "");
    }

    if (0u != result.f.valid)
    {
        /* Cast: c0 is a 6-bit field 0..43. */
        char     letter  = code39_char((uint8_t) result.f.c0);
        uint32_t command = result.f.command;

        printf("  decoded '%c' (read %s), fit %u/100, narrow bar %" PRIu32
               ".%" PRIu32 " %s\n"
               "  -> nav %" PRIu32
               " (0 none, 1 left, 2 right, 3 straight, 4 U-turn)\n",
               letter, scan.b_reversed ? "from the end" : "from the start",
               scan.fit_x100,
               /* Casts: tenths of a bin to whole and tenth mm (or ms). */
               (uint32_t) ((scan.narrow_x10 * unit) / TENTHS),
               (uint32_t) (scan.narrow_x10 * unit) % 10u,
               b_time ? "ms" : "mm", command);
    }
    else if (0u != count)
    {
        printf("  did not decode (\"py tools/console.py dump\" saves it)\n");
    }
    else
    {
        /* Nothing more to say. */
    }
}

/*!
 * @brief Print the last barcode capture's readings (one per encoder count)
 * for tools/console.py dump.
 */
static void
console_dump_barcode (void)
{
    barcode_scan_result_t   scan;
    packed_barcode_result_t result;
    uint16_t                count = barcode_get_last(g_bins,
                                                     BARCODE_SCAN_MAX_BINS,
                                                     &scan, &result);

    printf("DUMP %u readings, one per wheel count\n", count);

    for (uint32_t index = 0u; index < count; index++)
    {
        printf("%u%s", g_bins[index],
               (0u == ((index + 1u) % DUMP_PER_LINE)) ? "\n" : " ");
    }

    printf("\nDUMP END\n");
}

/*!
 * @brief Print the raw compass every IMU period for MAG_SAMPLES samples
 * (turn the car by hand meanwhile): checks whether the heading is usable
 * for turns (2026-11-17, wheel-count turns slip on the foam).
 */
static void
console_print_mag (void)
{
    printf("MAG forward_axis %u up_axis %u forward_sign %d (mG x y z)\n",
           (unsigned int) IMU_FORWARD_AXIS, (unsigned int) IMU_UP_AXIS,
           (int) IMU_FORWARD_SIGN);

    for (uint32_t sample = 0u; sample < MAG_SAMPLES; sample++)
    {
        int16_t mag_mg[MAG_AXES];

        if (imu_get_mag_mg(mag_mg))
        {
            printf("MAG %d %d %d\n", mag_mg[0], mag_mg[1], mag_mg[2]);
        }

        vTaskDelay(pdMS_TO_TICKS(MAG_PERIOD_MS));
    }

    printf("MAG END\n");
}

/*!
 * @brief Record the 3 IR sensors every CAPTURE_PERIOD_MS, then print them.
 *
 * Read-only: nothing moves. Recording first and printing afterwards keeps
 * the sampling regular (USB printing would delay it).
 */
static void
console_capture (void)
{
    TickType_t       wake  = xTaskGetTickCount();
    TickType_t const start = wake;
    int32_t          left;
    int32_t          right;
    int32_t          origin;

    motion_get_counts(&left, &right);
    origin = (left + right) / 2;

    printf("CAPTURE recording %u samples every %u ms\n", CAPTURE_SAMPLES,
           CAPTURE_PERIOD_MS);

    for (uint32_t index = 0u; index < CAPTURE_SAMPLES; index++)
    {
        line_read_raw(g_capture[index]);
        motion_get_counts(&left, &right);
        /* Cast: a hand push moves far less than 32767 counts (10 m). */
        g_capture_counts[index] = (int16_t) (((left + right) / 2) - origin);
        /* Cast: 8 s of ticks (1 ms each) fits 16 bits. */
        g_capture_ms[index] = (uint16_t) (xTaskGetTickCount() - start);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CAPTURE_PERIOD_MS));
    }

    printf("CAPTURE ms edge center outer counts\n");

    for (uint32_t index = 0u; index < CAPTURE_SAMPLES; index++)
    {
        printf("%u %u %u %u %d\n", g_capture_ms[index], g_capture[index][0],
               g_capture[index][1], g_capture[index][2],
               g_capture_counts[index]);
    }

    printf("CAPTURE END\n");
}

/*!
 * @brief Print the IMU tilt every IMU_PERIOD_MS for 15 s (live, no buffer).
 *
 * Columns: ms, pitch and roll in 0.1 deg, one-wheel lift in 0.1 mm (from
 * the averaged roll), wheel counts moved (average of both), steady 0/1.
 */
static void
console_capture_imu (void)
{
    TickType_t       wake  = xTaskGetTickCount();
    TickType_t const start = wake;
    int32_t          left;
    int32_t          right;
    int32_t          origin;
    uint32_t         index  = 0u;
    bool             b_stop = false;

    motion_get_counts(&left, &right);
    origin = (left + right) / 2;

    printf("IMU CAPTURE ms pitch_x10 roll_x10 lift_x10mm counts steady\n");

    while ((index < IMU_CAPTURE_SAMPLES) && (!b_stop))
    {
        uint32_t elapsed = xTaskGetTickCount() - start;  /* ms. */

        motion_get_counts(&left, &right);
        console_print_imu_row(elapsed, imu_get_tilt(),
                              ((left + right) / 2) - origin);
        b_stop = (IMU_STOP_KEY == getchar_timeout_us(0u));  /* From the PC. */
        index++;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
    }

    printf("IMU CAPTURE END\n");
}

/*!
 * @brief Print one IMU capture row (the 6 columns console.py reads).
 *
 * @param[in] elapsed  ms since the start.
 * @param[in] tilt     The tilt sample.
 * @param[in] counts   Wheel counts moved.
 */
static void
console_print_imu_row (uint32_t elapsed, packed_imu_tilt_t tilt,
                       int32_t counts)
{
    uint32_t lift   = tilt.f.lift_10th_mm;  /* Copied for PRIu32. */
    uint32_t steady = tilt.f.steady;

    printf("%" PRIu32 " %" PRId32 " %" PRId32 " %" PRIu32 " %" PRId32
           " %" PRIu32 "\n", elapsed,
           packed_sign_extend(tilt.f.pitch_10th_deg, IMU_TILT_BITS),
           packed_sign_extend(tilt.f.roll_10th_deg, IMU_TILT_BITS),
           lift, counts, steady);
}

/*!
 * @brief Print the tilt recorded during the last test drive.
 */
static void
console_print_imu_log (void)
{
    uint32_t count   = imu_get_log(g_log_tilt, g_log_counts, IMU_LOG_MAX);
    uint32_t highest = controller_get_status().f.max_hump_mm;

    printf("IMU LOG %" PRIu32 " samples from the last test drive\n", count);
    printf("IMU CAPTURE ms pitch_x10 roll_x10 lift_x10mm counts steady\n");

    for (uint32_t index = 0u; index < count; index++)
    {
        packed_imu_tilt_t tilt = { .raw = g_log_tilt[index] };

        console_print_imu_row(index * IMU_PERIOD_MS, tilt,
                              g_log_counts[index]);
    }

    printf("RAMP highest this drive: %" PRIu32 " mm\n", highest);
    printf("IMU CAPTURE END\n");
}

/*!
 * @brief Read a signed whole number typed after a command letter (ends at
 * Enter, a non-digit or NUMBER_MAX_CHARS characters).
 *
 * @return The number, 0 if none was typed.
 */
static int32_t
console_read_number (void)
{
    int32_t  value      = 0;
    bool     b_negative = false;
    bool     b_done     = false;
    uint32_t used       = 0u;

    while ((!b_done) && (used < NUMBER_MAX_CHARS))
    {
        int32_t key = getchar_timeout_us(NUMBER_WAIT_US);

        if (('-' == key) && (0u == used))
        {
            b_negative = true;
        }
        else if ((key >= '0') && (key <= '9'))
        {
            value = (value * DECIMAL) + (key - '0');
        }
        else
        {
            b_done = true;           /* Enter, timeout or anything else. */
        }

        used++;
    }

    return (b_negative ? -value : value);
}

/*!
 * @brief The console task: poll USB for a command letter.
 *
 * @param[in] p_arg  Unused.
 */
static void
console_task (void * p_arg)
{
    (void) p_arg;

    for (;;)
    {
        int32_t key = getchar_timeout_us(0u);

        if ('s' == key)
        {
            console_print_status();
        }
        else if ('r' == key)
        {
            uint16_t raw[LINE_LOGIC_SENSORS];

            line_read_raw(raw);
            printf("RAW edge %u center %u outer %u\n", raw[0], raw[1],
                   raw[2]);
        }
        else if ('w' == key)
        {
            console_save_now();
        }
        else if ('b' == key)
        {
            console_print_barcode();
        }
        else if ('c' == key)
        {
            console_capture();
        }
        else if ('i' == key)
        {
            console_capture_imu();
        }
        else if ('j' == key)
        {
            console_print_imu_log();
        }
        else if ('d' == key)
        {
            console_dump_barcode();
        }
        else if ('m' == key)
        {
            console_print_mag();
        }
        else if ('v' == key)
        {
            packed_controller_event_t event = { .raw = 0u };
            int32_t                   angle = console_read_number();

            angle = packed_clamp_i32(angle, -SERVO_LIMIT_DEG,
                                     SERVO_LIMIT_DEG);
            event.f.type    = EVT_SERVO_TEST;
            /* Cast: angle + 128 is 83..173 here. */
            event.f.payload = (uint32_t) (angle + SERVO_OFFSET);
            (void) controller_post_event(event);
        }
        else if ('o' == key)
        {
            packed_controller_event_t event = { .raw = 0u };

            event.f.type = EVT_SCAN_TEST;
            (void) controller_post_event(event);
        }
        else if ('t' == key)
        {
            packed_controller_event_t event = { .raw = 0u };

            event.f.type = EVT_TEST_DRIVE;
            (void) controller_post_event(event);
        }
        else if ('h' == key)
        {
            printf("console: s = status, r = raw IR values, "
                   "w = save calibrations to flash, b = last barcode, "
                   "d = its readings, c = record the IR sensors for 8 s, "
                   "i = print the IMU tilt (x stops it), "
                   "j = tilt from the last test drive, "
                   "t = barcode test drive (moves the car!), "
                   "o = obstacle scan test (no driving), "
                   "v<angle> = point the ultrasonic (e.g. v-30)\n");
        }
        else
        {
            /* No key, or not a command. */
        }

        vTaskDelay(pdMS_TO_TICKS(CONSOLE_POLL_MS));
    }
}

/*** end of file ***/
