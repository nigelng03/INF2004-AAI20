/** @file controller.c
 *
 * @brief Vehicle Controller: the mission state machine, buttons,
 * calibrations, and junction / barcode / obstacle handling.
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include "controller.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "barcode.h"
#include "code39.h"
#include "config.h"
#include "frame.h"
#include "imu.h"
#include "line.h"
#include "motion.h"
#include "motion_calc.h"
#include "pickup.h"
#include "scanner.h"
#include "storage.h"
#include "telemetry.h"
#include "ui.h"

#define EVENT_QUEUE_LENGTH     32u
#define SERVO_TEST_MASK        0xFFu
#define SERVO_TEST_OFFSET      128
#define PICKUP_TENTHS          10.0f   /* Tilt fields are in 0.1 deg. */
#define SCAN_REPORT_POINTS     32u
#define CONTROLLER_STACK_WORDS 2048u
#define REPORT_CHARS           160u
#define POLL_MS                10u
#define BUTTON_POLL_MS         20u
#define BLINK_FAST_MS          250u
#define BLINK_IDLE_MS          400u
#define SETTLE_MS              500u
#define SHOW_RESULT_MS         800u
#define SHOW_SPIN_RESULT_MS    1000u
#define START_DELAY_MS         700u
#define TEST_DRIVE_POLL_MS     10u
#define PING_SAMPLES           7u
#define PING_GAP_MS            70u
#define PING_RANGE_CM          150u
#define CAL_PING_GAP_MS        80u
#define WALL_MIN_CM            40u     /* Start at least this far away.  */
#define WALL_STOP_CM           25u     /* Stop the approach here.        */
#define WALL_TIMEOUT_MS        10000u
#define WALL_SPEED_MM_S        100
#define MIN_TRAVEL_CM          15.0f
#define SPIN_SPEED_MM_S        80
#define SPIN_TIMEOUT_MS        15000u
#define SPIN_POLL_MS           5u
#define SPIN_MIN_RUN           3u
#define SPIN_OVERSHOOT         2.5f    /* Give up after 2.5 x a half turn. */
#define WIDTH_MIN_MM           60.0f
#define WIDTH_MAX_MM           250.0f
#define EDGE_BLACK_LEVEL       7u      /* LINE_SEEN 0.45 of 15.           */
#define MOTOR_TEST_DUTY        60
#define MOTOR_TEST_MS          1000u
#define MOTOR_TEST_GAP_MS      800u
#define MOTOR_TEST_WHEELS      2u
#define TURN_SPEED_MM_S        120.0f
#define UTURN_DEG              180.0f
#define QUARTER_TURN_DEG       90.0f
#define LOST_TIMEOUT_FACTOR    3u
#define SPEED_ARG_MM_S         16u     /* SPEED command argument units.   */
#define RAD2DEG                57.29578f
#define PI_F                   3.14159265f
#define HALF                   0.5f
#define HALF_TURN_DEG          180.0f
#define FLOAT_SAME             1e-6f   /* Closer than this = same value.  */

/* Controller-private state (only this task touches it). */
typedef struct
{
    packed_vehicle_state_t state;
    packed_stop_reason_t   reason;
    packed_nav_cmd_t       pending;
    uint8_t                last_barcode;   /* Code 39 index, 63 = none. */
    uint8_t                max_hump_mm;   /* Highest this run. */
    bool                   obstacle_paused;
    bool                   crossing;
    bool                   remote_stop;
    bool                   remote_start;
    bool                   test_drive;       /* Console 't' asked for it.  */
    bool                   scan_test;        /* Console 'o' asked for it.  */
    float32_t              crossing_from;
    float32_t              crossing_clear_from;
    bool                   crossing_clearing;
    float32_t              last_error;
    uint32_t               lost_since_ms;
    int32_t                lost_left_start;  /* Counts when line was lost. */
    int32_t                lost_right_start;
    int8_t                 search_dir;       /* +1 = sweep left first.     */
    bool                   search_back;      /* true: on the other side.   */
    float32_t              speed_scale;      /* Remote SPEED; 1 = tuned.   */
} controller_state_t;

static QueueHandle_t      gh_events;          /* Events (.raw), 16 deep. */
static volatile uint32_t  g_status;           /* packed_controller_status_t. */
static controller_state_t g_ctrl;
static volatile bool       gb_stop_now;   /* Remote STOP, set by telemetry. */
static pickup_t            g_pickup;      /* Controller task only.          */
static bool                gb_picked_up;  /* A move was aborted: lifted.    */
/* Last motion-calibration result, kept in RAM so the USB console can show
 * it after the car is plugged back in (calibration is done without USB).
 */
static char               g_cal_report[REPORT_CHARS] =
    "no motion calibration run since power-on";

static uint32_t    controller_now_ms(void);
static void        controller_publish_status(void);
static void        controller_set_state(packed_vehicle_state_t state,
                                        packed_stop_reason_t reason);
static bool        controller_abort_requested(void);
static bool        controller_picked_up(void);
static float32_t   controller_tuned(float32_t speed);
static void        controller_stop(packed_stop_reason_t reason);
static void        controller_end_crossing(void);
static void        controller_save_calibrations(void);
static void        controller_calibrate_line(void);
static uint16_t    controller_steady_ping(void);
static bool        controller_edge_black(void);
static ui_button_t controller_wait_go_or_cal(uint32_t rgb);
static float32_t   controller_counts_moved(int32_t left_start,
                                           int32_t right_start);
static float32_t   controller_measure_distance(int32_t * p_length);
static void        controller_spin_step(float32_t mm_per_count,
                                        float32_t track_mm, int32_t length);
static void        controller_calibrate_motion(void);
static void        controller_motor_check(void);
static void        controller_test_drive(void);
static void        controller_print_clearance(char const * p_name,
                                              int16_t clear_cm,
                                              bool b_blocked, bool b_unseen);
static void        controller_report_scan(packed_obstacle_profile_t profile,
                                          obstacle_profile_detail_t const *
                                          p_detail);
static void        controller_scan_test(void);
static void        controller_wait_released(void);
static void        controller_start(void);
static void        controller_handle_junction(void);
static void        controller_act_on_barcode(packed_nav_cmd_t command);
static void        controller_handle_barcode(packed_controller_event_t event);
static void        controller_handle_remote(packed_controller_event_t event);
static void        controller_handle_event(packed_controller_event_t event);
static void        controller_state_idle(ui_press_t go_press,
                                         ui_press_t cal_press);
static bool        controller_hold_through_crossing(
                       packed_line_status_t line, float32_t base);
static void        controller_steer(packed_line_status_t line,
                                    float32_t base);
static void        controller_enter_lost(packed_line_status_t line);
static void        controller_state_follow(void);
static void        controller_state_lost(void);
static void        controller_state_avoid(void);
static void        controller_state_stopped(ui_press_t go_press,
                                            ui_press_t cal_press);
static void        controller_task(void * p_arg);

/*!
 * @brief Create the event queue and load stored calibrations.
 */
void
controller_init (void)
{
    storage_calibration_t stored;

    gh_events = xQueueCreate(EVENT_QUEUE_LENGTH, sizeof(uint32_t));
    configASSERT(NULL != gh_events);
    g_ctrl.state        = STATE_IDLE;
    g_ctrl.last_barcode = CODE39_NO_SYMBOL;
    g_ctrl.speed_scale  = 1.0f;
    pickup_init(&g_pickup, PICKUP_DARK_MS, PICKUP_MAX_DARK_MS,
                PICKUP_TILT_DEG);

    if (storage_load(&stored))
    {
        line_apply_calibration(&stored.line);
        motion_set_calibration(stored.mm_per_count, stored.track_width_mm,
                               stored.motion_calibrated);
        printf("calibration loaded from flash (motion calibrated %u)\n",
               stored.motion_calibrated ? 1u : 0u);
    }
}

/*!
 * @brief Start the controller task.
 */
void
controller_start_task (void)
{
    BaseType_t result = xTaskCreate(controller_task, "control",
                                    CONTROLLER_STACK_WORDS, NULL,
                                    PRIO_CONTROLLER, NULL);

    configASSERT(pdPASS == result);
}

/*!
 * @brief Post an event from a task (never blocks).
 *
 * @param[in] event  The event.
 *
 * @return false if the queue is full or not created yet.
 */
bool
controller_post_event (packed_controller_event_t event)
{
    return ((NULL != gh_events)
            && (pdTRUE == xQueueSend(gh_events, &event.raw, 0u)));
}

/*!
 * @brief Post an event, waiting up to timeout_ms for room (for events that
 * must not be lost while the controller is busy in a blocking move).
 *
 * @param[in] event       The event.
 * @param[in] timeout_ms  Longest wait.
 *
 * @return false if the queue stayed full.
 */
bool
controller_post_event_wait (packed_controller_event_t event,
                            uint32_t timeout_ms)
{
    return ((NULL != gh_events)
            && (pdTRUE == xQueueSend(gh_events, &event.raw,
                                     pdMS_TO_TICKS(timeout_ms))));
}

/*!
 * @brief Post an event from an ISR.
 *
 * @param[in] event  The event.
 *
 * @return false if the queue is full or not created yet.
 */
bool
controller_post_event_from_isr (packed_controller_event_t event)
{
    BaseType_t b_woken = pdFALSE;
    bool       b_ok    = (NULL != gh_events)
                         && (pdTRUE == xQueueSendFromISR(gh_events,
                                                         &event.raw,
                                                         &b_woken));

    portYIELD_FROM_ISR(b_woken);

    return (b_ok);
}

/*!
 * @brief The latest published controller status.
 *
 * @return The packed status.
 */
packed_controller_status_t
controller_get_status (void)
{
    packed_controller_status_t status;

    status.raw = packed_read(&g_status);

    return (status);
}

/*!
 * @brief The text of the last motion calibration result.
 *
 * @return A NUL-terminated string.
 */
char const *
controller_calibration_report (void)
{
    return (g_cal_report);
}

/*!
 * @brief Milliseconds since the scheduler started.
 *
 * @return The FreeRTOS tick count in ms.
 */
static uint32_t
controller_now_ms (void)
{
    /* Cast: TickType_t is 32-bit here (configUSE_16_BIT_TICKS 0). */
    return ((uint32_t) (xTaskGetTickCount() * portTICK_PERIOD_MS));
}

/*!
 * @brief Publish the packed controller status (one 32-bit store).
 */
static void
controller_publish_status (void)
{
    packed_controller_status_t status = { .raw = 0u };

    status.f.state          = g_ctrl.state;
    status.f.stop_reason    = g_ctrl.reason;
    status.f.pending_nav    = g_ctrl.pending;
    status.f.last_barcode   = g_ctrl.last_barcode;
    status.f.max_hump_mm    = g_ctrl.max_hump_mm;
    status.f.obstacle_pause = g_ctrl.obstacle_paused;
    status.f.crossing_hold  = g_ctrl.crossing;
    packed_publish(&g_status, status.raw);
}

/*!
 * @brief Change state (and stop reason) and send a telemetry frame now.
 *
 * @param[in] state   The new state.
 * @param[in] reason  Why (STOP_NONE unless stopping).
 */
static void
controller_set_state (packed_vehicle_state_t state,
                      packed_stop_reason_t reason)
{
    if (state != g_ctrl.state)
    {
        uint32_t from_state  = g_ctrl.state;
        uint32_t to_state    = state;
        uint32_t reason_code = reason;

        printf("STATE %" PRIu32 " -> %" PRIu32 " (reason %" PRIu32 ")\n",
               from_state, to_state, reason_code);
        g_ctrl.state  = state;
        g_ctrl.reason = reason;
        telemetry_notify_state();
    }
}

/*!
 * @brief Should a blocking move stop (button pressed or remote STOP)?
 *
 * @return true to abort.
 */
static bool
controller_abort_requested (void)
{
    return ((ui_any_pressed()) || (g_ctrl.remote_stop) || (gb_stop_now)
            || (controller_picked_up()));
}

/*!
 * @brief Has the car been lifted off the track? (Updates the detector;
 * call it often while the motors may run, including inside blocking moves
 * through controller_abort_requested.)
 *
 * @return true if picked up (gb_picked_up is then set for controller_stop).
 */
static bool
controller_picked_up (void)
{
    packed_line_status_t line  = line_get_status();
    packed_imu_status_t  imu   = imu_get_status();
    packed_imu_tilt_t    tilt  = imu_get_tilt();
    float32_t            pitch = packed_sign_extend(tilt.f.pitch_10th_deg,
                                                    IMU_TILT_BITS)
                                 / PICKUP_TENTHS;
    float32_t            roll  = packed_sign_extend(tilt.f.roll_10th_deg,
                                                    IMU_TILT_BITS)
                                 / PICKUP_TENTHS;
    bool                 b_picked;

    b_picked = pickup_update(&g_pickup, (0u != line.f.dark),
                             (0u != imu.f.on_ramp),
                             fmaxf(fabsf(pitch), fabsf(roll)),
                             controller_now_ms());

    if (b_picked)
    {
        gb_picked_up = true;
    }

    return (b_picked);
}

/*!
 * @brief A remote STOP arrived (telemetry, MQTT callback): abort any
 * blocking move now. The STOP event itself only reaches the controller
 * after the move, which on 10 Nov meant a bypass ran 6 s past STOP.
 */
void
controller_request_stop (void)
{
    gb_stop_now = true;
}

/*!
 * @brief Scale a line-following speed to the calibrated mm per count.
 *
 * Line-following speeds were tuned at TUNED_AT_MM_PER_COUNT; this keeps the
 * same wheel encoder rates whatever the calibrated mm-per-count is.
 *
 * @param[in] speed  The tuned speed in mm/s.
 *
 * @return The speed to command.
 */
static float32_t
controller_tuned (float32_t speed)
{
    float32_t mm_per_count;
    float32_t track_width_mm;

    motion_get_calibration(&mm_per_count, &track_width_mm);

    return (((speed * mm_per_count) / TUNED_AT_MM_PER_COUNT)
            * g_ctrl.speed_scale);
}

/*!
 * @brief Stop the car and show why.
 *
 * @param[in] reason  The stop reason.
 */
static void
controller_stop (packed_stop_reason_t reason)
{
    motion_stop();

    if (gb_picked_up)
    {
        reason = STOP_PICKED_UP;      /* A move was aborted by the lift. */
    }

    gb_picked_up = false;
    controller_set_state(STATE_STOPPED, reason);

    if (STOP_PICKED_UP == reason)
    {
        printf("PICKED UP: motors stopped (end of demo)\n");
    }

    while (ui_any_pressed())
    {
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));      /* Swallow the press. */
    }

    (void) ui_button_update(UI_BUTTON_GO);
    (void) ui_button_update(UI_BUTTON_CAL);
    g_ctrl.remote_stop = false;
    gb_stop_now        = false;
    ui_show(UI_RED);
    ui_beep(1u, 500u, 800u);
}

/*!
 * @brief Leave crossing mode and forget the steering history.
 */
static void
controller_end_crossing (void)
{
    g_ctrl.crossing          = false;
    g_ctrl.crossing_clearing = false;
    g_ctrl.last_error        = 0.0f;
    line_request_reset();
}

/*!
 * @brief Save the line and motion calibrations to flash.
 */
static void
controller_save_calibrations (void)
{
    storage_calibration_t stored;

    (void) line_get_calibration(&stored.line);
    motion_get_calibration(&stored.mm_per_count, &stored.track_width_mm);
    stored.motion_calibrated = motion_is_calibrated();

    if (!storage_save(&stored))
    {
        printf("flash save failed\n");
    }
}

/*!
 * @brief Line calibration: slide the car over the line for 6 s.
 */
static void
controller_calibrate_line (void)
{
    line_logic_calib_t line_cal;
    bool               b_ok;

    controller_set_state(STATE_CALIBRATING, STOP_NONE);
    ui_show(UI_BLUE);
    ui_beep(2u, 100u, 2000u);
    line_logic_calib_begin(&line_cal);

    for (uint32_t elapsed_ms = 0u; elapsed_ms < LINE_CALIB_MS;
         elapsed_ms += POLL_MS)
    {
        uint16_t raw[LINE_LOGIC_SENSORS];

        line_read_raw(raw);
        line_logic_calib_feed(&line_cal, raw);
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }

    b_ok = line_logic_calib_finish(&line_cal);
    printf("line calibration %s lo %u %u %u hi %u %u %u outer_ok %u\n",
           b_ok ? "OK" : "FAILED", line_cal.lo[0], line_cal.lo[1],
           line_cal.lo[2], line_cal.hi[0], line_cal.hi[1], line_cal.hi[2],
           line_cal.outer_ok ? 1u : 0u);

    if (b_ok)
    {
        line_apply_calibration(&line_cal);
        controller_save_calibrations();
        ui_show(UI_GREEN);
        ui_beep(1u, 500u, 2500u);

        if (!line_cal.outer_ok)
        {
            ui_beep(2u, 60u, 900u);
        }
    }
    else
    {
        ui_show(UI_RED);
        ui_beep(3u, 150u, 600u);
    }

    vTaskDelay(pdMS_TO_TICKS(SHOW_RESULT_MS));
    controller_set_state(STATE_IDLE, STOP_NONE);
}

/*!
 * @brief Median of up to 7 pings straight ahead.
 *
 * @return Distance in cm, or DISTANCE_NONE_CM.
 */
static uint16_t
controller_steady_ping (void)
{
    uint16_t readings[PING_SAMPLES];
    uint32_t count  = 0u;
    uint16_t result = DISTANCE_NONE_CM;

    for (uint32_t sample = 0u; sample < PING_SAMPLES; sample++)
    {
        uint16_t distance = scanner_ping_cm(PING_RANGE_CM);

        if (DISTANCE_NONE_CM != distance)
        {
            readings[count] = distance;
            count++;
        }

        vTaskDelay(pdMS_TO_TICKS(PING_GAP_MS));
    }

    if (count > 0u)
    {
        for (uint32_t index = 1u; index < count; index++)
        {
            uint16_t key  = readings[index];
            uint32_t slot = index;

            while ((slot > 0u) && (readings[slot - 1u] > key))
            {
                readings[slot] = readings[slot - 1u];
                slot--;
            }

            readings[slot] = key;
        }

        result = readings[count / 2u];
    }

    return (result);
}

/*!
 * @brief Does the edge line sensor see black?
 *
 * @return true if it does.
 */
static bool
controller_edge_black (void)
{
    return (line_get_status().f.edge >= EDGE_BLACK_LEVEL);
}

/*!
 * @brief Blink until GP20 or GP21 is tapped.
 *
 * @param[in] rgb  The colour to blink.
 *
 * @return Which button was tapped.
 */
static ui_button_t
controller_wait_go_or_cal (uint32_t rgb)
{
    ui_button_t button  = UI_BUTTON_GO;
    bool        b_found = false;

    while (!b_found)
    {
        if ((ui_button_pressed(UI_BUTTON_GO))
            || (ui_button_pressed(UI_BUTTON_CAL)))
        {
            button  = ui_button_pressed(UI_BUTTON_GO) ? UI_BUTTON_GO
                                                      : UI_BUTTON_CAL;
            b_found = true;

            while (ui_any_pressed())
            {
                vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
            }

            (void) ui_button_update(UI_BUTTON_GO);
            (void) ui_button_update(UI_BUTTON_CAL);
            ui_show(UI_OFF);
        }
        else
        {
            ui_blink(rgb, BLINK_FAST_MS);
            vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
        }
    }

    return (button);
}

/*!
 * @brief Average wheel travel in counts since a starting point.
 *
 * @param[in] left_start   Left count at the start.
 * @param[in] right_start  Right count at the start.
 *
 * @return (|left moved| + |right moved|) / 2.
 */
static float32_t
controller_counts_moved (int32_t left_start, int32_t right_start)
{
    int32_t   left;
    int32_t   right;
    float32_t moved_left;
    float32_t moved_right;

    motion_get_counts(&left, &right);
    /* Casts: count differences to float for the average. */
    moved_left  = fabsf((float32_t) (left - left_start));
    moved_right = fabsf((float32_t) (right - right_start));

    return ((moved_left + moved_right) * HALF);
}

/*!
 * @brief Calibration step 1: drive toward a wall and measure mm per count.
 *
 * @param[out] p_length  Characters written to the report so far.
 *
 * @return mm per count, or 0 if the step failed.
 */
static float32_t
controller_measure_distance (int32_t * p_length)
{
    float32_t mm_per_count = 0.0f;
    uint16_t  start_cm;
    int32_t   left_start;
    int32_t   right_start;

    scanner_point(0);
    vTaskDelay(pdMS_TO_TICKS(SETTLE_MS));
    start_cm = controller_steady_ping();
    motion_get_counts(&left_start, &right_start);

    if ((DISTANCE_NONE_CM != start_cm) && (start_cm >= WALL_MIN_CM))
    {
        TickType_t start   = xTaskGetTickCount();
        bool       b_close = false;
        uint16_t   end_cm;
        float32_t  counts;

        motion_command(MOTION_SPEED, WALL_SPEED_MM_S, WALL_SPEED_MM_S);

        while ((!b_close) && ((xTaskGetTickCount() - start)
                              < pdMS_TO_TICKS(WALL_TIMEOUT_MS)))
        {
            uint16_t distance = scanner_ping_cm(PING_RANGE_CM);

            b_close = (DISTANCE_NONE_CM != distance)
                      && (distance <= WALL_STOP_CM);

            if (!b_close)
            {
                vTaskDelay(pdMS_TO_TICKS(CAL_PING_GAP_MS));
            }
        }

        motion_stop();
        vTaskDelay(pdMS_TO_TICKS(SETTLE_MS));
        end_cm = controller_steady_ping();
        counts = controller_counts_moved(left_start, right_start);

        if (DISTANCE_NONE_CM != end_cm)
        {
            mm_per_count = motion_calc_mm_per_count(start_cm, end_cm, counts,
                                                    MIN_TRAVEL_CM);
        }

        *p_length = snprintf(g_cal_report, sizeof(g_cal_report),
                             "distance: wall %u -> %u cm over %.0f counts",
                             start_cm, end_cm, counts);
    }
    else
    {
        *p_length = snprintf(g_cal_report, sizeof(g_cal_report),
                             "distance: no wall 40-150 cm ahead (read %u)",
                             start_cm);
    }

    return (mm_per_count);
}

/*!
 * @brief Calibration step 2: spin on a long straight line and measure the
 * track width from two line sightings 180 degrees apart.
 *
 * @param[in] mm_per_count  The (new or kept) distance per count.
 * @param[in] track_mm      The track width to keep if this step fails.
 * @param[in] length        Characters already in the report.
 */
static void
controller_spin_step (float32_t mm_per_count, float32_t track_mm,
                      int32_t length)
{
    motion_calc_tracker_t tracker;
    TickType_t            start;
    int32_t               left_start;
    int32_t               right_start;
    float32_t             expected;
    float32_t             spun;
    float32_t             width = 0.0f;
    bool                  b_done = false;
    bool                  b_ok;
    /* Cast: snprintf returned a non-negative length below the buffer size,
     * clamped below to be safe.
     */
    size_t                used = (size_t) packed_clamp_i32(
        length, 0, (int32_t) (sizeof(g_cal_report) - 1u));

    ui_show(UI_BLUE);
    motion_set_calibration(mm_per_count, track_mm, false); /* Real mm/s. */
    motion_calc_tracker_init(&tracker);
    motion_get_counts(&left_start, &right_start);
    expected = ((PI_F * DEFAULT_TRACK_WIDTH_MM) / 2.0f) / mm_per_count;
    motion_command(MOTION_SPEED, -SPIN_SPEED_MM_S, SPIN_SPEED_MM_S);
    start = xTaskGetTickCount();

    while ((!b_done) && ((xTaskGetTickCount() - start)
                         < pdMS_TO_TICKS(SPIN_TIMEOUT_MS)))
    {
        float32_t moved = controller_counts_moved(left_start, right_start);

        b_done = (motion_calc_tracker_add(&tracker, moved,
                                          controller_edge_black(),
                                          SPIN_MIN_RUN) >= MOTION_CALC_RUNS)
                 || (moved > (SPIN_OVERSHOOT * expected));

        if (!b_done)
        {
            vTaskDelay(pdMS_TO_TICKS(SPIN_POLL_MS));
        }
    }

    motion_stop();
    spun = controller_counts_moved(left_start, right_start);

    if (tracker.found >= MOTION_CALC_RUNS)
    {
        width = motion_calc_track_width(tracker.mids[1] - tracker.mids[0],
                                        mm_per_count);
    }

    b_ok = (width >= WIDTH_MIN_MM) && (width <= WIDTH_MAX_MM);
    (void) snprintf(&g_cal_report[used], sizeof(g_cal_report) - used,
                    "spin: saw the line %u time(s) (need 2), spun %.0f "
                    "counts (~%.0f deg), width %.1f mm -> %s",
                    tracker.found, spun, (spun * HALF_TURN_DEG) / expected,
                    width, b_ok ? "OK" : "FAILED");
    printf("  %s\n", g_cal_report);
    motion_set_calibration(mm_per_count, b_ok ? width : track_mm, b_ok);
    controller_save_calibrations();
    ui_show(b_ok ? UI_GREEN : UI_RED);

    if (b_ok)
    {
        ui_beep(1u, 900u, 2500u);
    }
    else
    {
        ui_beep(3u, 150u, 600u);
    }

    vTaskDelay(pdMS_TO_TICKS(SHOW_SPIN_RESULT_MS));
    controller_set_state(STATE_IDLE, STOP_NONE);
}

/*!
 * @brief Motion self-calibration: wall approach (or keep the measured
 * distance), then the spin step.
 */
static void
controller_calibrate_motion (void)
{
    float32_t   old_mm_per_count;
    float32_t   track_mm;
    float32_t   mm_per_count = 0.0f;
    int32_t     length       = 0;
    bool        b_have_measured;
    bool        b_spin       = false;
    ui_button_t choice;

    controller_set_state(STATE_CALIBRATING, STOP_NONE);
    motion_get_calibration(&old_mm_per_count, &track_mm);
    b_have_measured = (fabsf(old_mm_per_count - DEFAULT_MM_PER_COUNT)
                       > FLOAT_SAME);
    printf("MOTION CALIBRATION step 1: face a wall 40-150 cm away, press GP20"
           "%s\n", b_have_measured
           ? " (or GP21 to keep the measured distance and skip to the spin)"
           : "");
    ui_beep(1u, 100u, 1500u);
    choice = controller_wait_go_or_cal(UI_CYAN);
    ui_show(UI_BLUE);

    if ((UI_BUTTON_CAL == choice) && b_have_measured)
    {
        mm_per_count = old_mm_per_count;
        length       = snprintf(g_cal_report, sizeof(g_cal_report),
                                "distance: kept %.4f mm/count; ",
                                mm_per_count);
        b_spin       = true;
    }
    else
    {
        mm_per_count = controller_measure_distance(&length);
        printf("  %s\n", g_cal_report);

        if ((mm_per_count > 0.0f) && (length >= 0))
        {
            /* Cast: length is 0..159 here (snprintf into a 160-char
             * buffer), so it fits size_t.
             */
            size_t used = (size_t) packed_clamp_i32(
                length, 0, (int32_t) (sizeof(g_cal_report) - 1u));

            length += snprintf(&g_cal_report[used],
                               sizeof(g_cal_report) - used,
                               " = %.4f mm/count; ", mm_per_count);
            motion_set_calibration(mm_per_count, track_mm,
                                   motion_is_calibrated());
            controller_save_calibrations();    /* Keep the distance anyway. */
            ui_beep(1u, 400u, 2500u);
            printf("MOTION CALIBRATION step 2: car mid-way along a long "
                   "straight line, press GP20\n");
            ui_beep(2u, 100u, 1500u);
            ui_wait_go(UI_CYAN);
            b_spin = true;
        }
        else
        {
            /* Cast: length is 0..159 here, so it fits size_t. */
            size_t used = (size_t) packed_clamp_i32(
                length, 0, (int32_t) (sizeof(g_cal_report) - 1u));

            (void) snprintf(&g_cal_report[used], sizeof(g_cal_report) - used,
                            " -> FAILED");
            ui_show(UI_RED);
            ui_beep(3u, 150u, 600u);
            controller_set_state(STATE_IDLE, STOP_NONE);
        }
    }

    if (b_spin)
    {
        controller_spin_step(mm_per_count, track_mm, length);
    }
}

/*!
 * @brief Motor check (wheels lifted): each wheel at 60 % for 1 s.
 */
static void
controller_motor_check (void)
{
    for (uint32_t wheel = 0u; wheel < MOTOR_TEST_WHEELS; wheel++)
    {
        bool    b_right = (0u != wheel);
        int32_t left_start;
        int32_t right_start;
        int32_t left_end;
        int32_t right_end;

        ui_show(b_right ? UI_BLUE : UI_RED);
        ui_beep(1u, 100u, 2000u);
        motion_get_counts(&left_start, &right_start);
        motion_command(MOTION_DUTY, b_right ? 0 : MOTOR_TEST_DUTY,
                       b_right ? MOTOR_TEST_DUTY : 0);
        vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_MS));
        motion_stop();
        motion_get_counts(&left_end, &right_end);
        printf("motor check %s: encoder change L %" PRId32 " R %" PRId32 "\n",
               b_right ? "right" : "left", left_end - left_start,
               right_end - right_start);
        vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_GAP_MS));
    }

    ui_show(UI_OFF);
}

/*!
 * @brief Barcode test drive (GP20 + GP21 pressed together, or console 't'):
 * from IDLE, drive straight for
 * BARCODE_TEST_MM without following a line, then stop. The wheels turn,
 * so a barcode on the way is read by wheel distance, as on the track.
 * Any button stops it.
 */
static void
controller_test_drive (void)
{
    bool b_done;

    ui_show(UI_CYAN);
    ui_beep(3u, 120u, 1800u);
    vTaskDelay(pdMS_TO_TICKS(START_DELAY_MS));
    g_ctrl.max_hump_mm = 0u;          /* Report only this drive's ramps. */
    controller_publish_status();      /* Telemetry shows the reset now. */
    imu_start_log();                  /* Read back later: console 'j'. */
    b_done = motion_drive_distance(BARCODE_TEST_MM, BARCODE_TEST_SPEED_MM_S,
                                   controller_abort_requested);
    motion_stop();
    ui_show(UI_OFF);
    printf("TEST DRIVE %s\n", b_done ? "done" : "stopped early");

    /* A button that stopped the drive must not also count as a tap. */
    controller_wait_released();
}

/*!
 * @brief Print one side's clearance ("open" or the gap in cm).
 *
 * @param[in] p_name      "left" or "right".
 * @param[in] clear_cm    The gap, or OBSTACLE_OPEN_CM.
 * @param[in] b_blocked   true if too narrow to pass.
 * @param[in] b_unseen    true if the obstacle reaches that end of the scan.
 */
static void
controller_print_clearance (char const * p_name, int16_t clear_cm,
                            bool b_blocked, bool b_unseen)
{
    if (b_unseen)
    {
        printf(" %s: goes past the end of the scan (BLOCKED)", p_name);
    }
    else if (OBSTACLE_OPEN_CM == clear_cm)
    {
        printf(" %s open", p_name);
    }
    else
    {
        printf(" %s %d cm%s", p_name, clear_cm, b_blocked ? " (BLOCKED)" : "");
    }
}

/*!
 * @brief Print a scan and its profile, and publish the profile (MQTT
 * event EVT_OBSTACLE).
 *
 * @param[in] profile   The profile.
 * @param[in] p_detail  Its extents and clearances.
 */
static void
controller_report_scan (packed_obstacle_profile_t profile,
                        obstacle_profile_detail_t const * p_detail)
{
    obstacle_profile_point_t  points[SCAN_REPORT_POINTS];
    packed_controller_event_t event = { .raw = 0u };
    uint8_t                   count = scanner_last_scan(points,
                                                        SCAN_REPORT_POINTS);
    /* Bit-fields copied into uint32_t so they match the PRIu32 format. */
    uint32_t                  distance = profile.f.distance_cm;
    uint32_t                  width    = profile.f.width_cm;
    bool                      b_left   = (0u != profile.f.left_blocked);
    bool                      b_right  = (0u != profile.f.right_blocked);

    printf("SCAN angle(deg, + = left):distance(cm, 511 = no echo)\n ");

    for (uint32_t index = 0u; index < count; index++)
    {
        int32_t  angle    = points[index].angle_deg;
        uint32_t range_cm = points[index].distance_cm;

        printf(" %" PRId32 ":%" PRIu32, angle, range_cm);
    }

    if (0u == profile.f.valid)
    {
        printf("\nOBSTACLE none in the car's path (+-%d deg)\n",
               OBSTACLE_PATH_DEG);
    }
    else
    {
        printf("\nOBSTACLE closest %" PRIu32 " cm, width %" PRIu32
               " cm (edges %d cm right .. %d cm left of centre)\n"
               "  clearance:", distance, width, p_detail->right_extent_cm,
               p_detail->left_extent_cm);
        controller_print_clearance("left", p_detail->left_clear_cm, b_left,
                                   p_detail->b_left_unseen);
        printf(",");
        controller_print_clearance("right", p_detail->right_clear_cm, b_right,
                                   p_detail->b_right_unseen);
        printf(" -> %s\n", (b_left && b_right) ? "NO ROOM: stop"
               : ((0u != profile.f.side_left) ? "bypass on the LEFT"
                                              : "bypass on the RIGHT"));
    }

    event.f.type    = EVT_OBSTACLE;
    event.f.payload = profile.raw & EVENT_PAYLOAD_MASK;
    telemetry_forward_event(event);
}

/*!
 * @brief Scan test (console 'o', IDLE): scan and report, no driving.
 */
static void
controller_scan_test (void)
{
    obstacle_profile_detail_t detail;
    packed_obstacle_profile_t profile;

    ui_show(UI_PURPLE);
    printf("SCAN TEST: scanning %d..%d deg (no driving)\n", SCAN_START_DEG,
           SCAN_STOP_DEG);
    profile = scanner_scan(&detail);
    controller_report_scan(profile, &detail);
    ui_show(UI_OFF);
    ui_beep(1u, 300u, (0u != profile.f.valid) ? 3000u : 700u);
    printf("SCAN END\n");
}

/*!
 * @brief Wait until no button is pressed, then let the button logic see
 * the release, so it is not taken as a tap or hold afterwards.
 */
static void
controller_wait_released (void)
{
    while (ui_any_pressed())
    {
        vTaskDelay(pdMS_TO_TICKS(TEST_DRIVE_POLL_MS));
    }

    (void) ui_button_update(UI_BUTTON_GO);
    (void) ui_button_update(UI_BUTTON_CAL);
}

/*!
 * @brief Start driving: countdown, zero the IMU, reset, FOLLOW.
 */
static void
controller_start (void)
{
    ui_show(UI_GREEN);
    ui_beep(3u, 120u, 1800u);
    imu_request_zero();               /* The car is still during the beeps. */
    vTaskDelay(pdMS_TO_TICKS(START_DELAY_MS));
    line_request_reset();
    g_ctrl.pending         = NAV_NONE;
    g_ctrl.last_error      = 0.0f;
    g_ctrl.crossing        = false;
    g_ctrl.obstacle_paused = false;
    g_ctrl.max_hump_mm     = 0u;      /* A new run. */
    gb_picked_up           = false;
    controller_publish_status();
    controller_set_state(STATE_FOLLOW, STOP_NONE);
}

/*!
 * @brief At a junction: do the pending turn, or go straight.
 */
static void
controller_handle_junction (void)
{
    packed_nav_cmd_t action = (NAV_NONE != g_ctrl.pending) ? g_ctrl.pending
                                                           : NAV_STRAIGHT;

    g_ctrl.pending = NAV_NONE;

    if ((NAV_LEFT == action) || (NAV_RIGHT == action))
    {
        (void) motion_drive_distance(SENSOR_TO_AXLE_MM, BARCODE_SPEED_MM_S,
                                     controller_abort_requested);
        (void) motion_turn((NAV_LEFT == action) ? QUARTER_TURN_DEG
                                                : -QUARTER_TURN_DEG,
                           TURN_SPEED_MM_S, controller_abort_requested);
        controller_end_crossing();
    }
}

/*!
 * @brief A barcode capture: remember and act on it while following. While
 * IDLE, beep once (high) for a good read and twice (low) for a failed one,
 * so the sensor can be tested by sliding the car over a sheet by hand.
 *
 * @param[in] event  An EVT_BARCODE event.
 */
static void
controller_handle_barcode (packed_controller_event_t event)
{
    packed_barcode_result_t result = { .raw = event.f.payload };

    if (0u != result.f.valid)
    {
        /* Casts: c0 is a 6-bit field and command a 3-bit field. */
        uint8_t          symbol  = (uint8_t) result.f.c0;
        packed_nav_cmd_t command = (packed_nav_cmd_t) result.f.command;
        uint32_t         nav     = command;

        g_ctrl.last_barcode = symbol;
        printf("BARCODE '%c' -> nav %" PRIu32 "\n", code39_char(symbol), nav);

        if (STATE_FOLLOW == g_ctrl.state)
        {
            ui_beep(1u, 80u, 3000u);     /* Short: the car is moving. */
            controller_act_on_barcode(command);
        }
        else if (STATE_IDLE == g_ctrl.state)
        {
            ui_beep(1u, 300u, 3000u);    /* Hand/test drive: read OK. */
        }
        else
        {
            /* Calibrating, lost, avoiding or stopped: report only. */
        }
    }
    else
    {
        printf("BARCODE capture did not decode (console 'b' shows it)\n");

        if (STATE_IDLE == g_ctrl.state)
        {
            ui_beep(2u, 200u, 700u);     /* Hand/test drive: failed. */
        }
        else if (STATE_FOLLOW == g_ctrl.state)
        {
            ui_beep(2u, 60u, 700u);      /* Short: the car is moving. */
        }
        else
        {
            /* Calibrating, lost, avoiding or stopped: report only. */
        }
    }
}

/*!
 * @brief Act on a barcode command read while following the line.
 *
 * @param[in] command  The command the barcode maps to.
 */
static void
controller_act_on_barcode (packed_nav_cmd_t command)
{
    if (NAV_STOP == command)
    {
        controller_stop(STOP_BARCODE);
    }
    else if (NAV_UTURN == command)
    {
        (void) motion_turn(UTURN_DEG, TURN_SPEED_MM_S,
                           controller_abort_requested);
        controller_end_crossing();
    }
    else if (NAV_NONE != command)
    {
        g_ctrl.pending = command;       /* Done at the next junction. */
    }
    else
    {
        /* An unknown letter: just report it. */
    }
}

/*!
 * @brief A remote command from MQTT.
 *
 * @param[in] event  An EVT_REMOTE_CMD event.
 */
static void
controller_handle_remote (packed_controller_event_t event)
{
    /* Cast: the payload holds the 8-bit command byte. */
    frame_command_t command = { .raw = (uint8_t) event.f.payload };

    if (RCMD_START == command.f.cmd)
    {
        g_ctrl.remote_start = true;
    }
    else if (RCMD_STOP == command.f.cmd)
    {
        g_ctrl.remote_stop = true;
    }
    else if (RCMD_SPEED == command.f.cmd)
    {
        uint32_t speed_mm_s = command.f.arg * SPEED_ARG_MM_S;

        g_ctrl.speed_scale = (0u != command.f.arg)
                             ? (speed_mm_s / FOLLOW_SPEED_MM_S) : 1.0f;
    }
    else if ((RCMD_NAV == command.f.cmd) && (STATE_IDLE == g_ctrl.state))
    {
        /* Turn test (tools/live.py keys l / r / u): turn on the spot now,
         * with the same turn as the obstacle bypass, so the real angle on
         * the mat can be checked and TURN_ANGLE_SCALE set.
         */
        float32_t degrees = 0.0f;

        if (NAV_LEFT == command.f.arg)
        {
            degrees = QUARTER_TURN_DEG;
        }
        else if (NAV_RIGHT == command.f.arg)
        {
            degrees = -QUARTER_TURN_DEG;
        }
        else if (NAV_UTURN == command.f.arg)
        {
            degrees = UTURN_DEG;
        }
        else
        {
            /* Straight or stop: nothing to turn. */
        }

        if (fabsf(degrees) > 1.0f)
        {
            gb_stop_now = false;
            printf("TURN TEST %d deg\n", (int) degrees);
            (void) motion_turn(degrees, BYPASS_TURN_SPEED_MM_S,
                               controller_abort_requested);
        }
    }
    else if (RCMD_NAV == command.f.cmd)
    {
        /* Cast: frame_unpack_command() accepted only arg < NAV_COUNT. */
        g_ctrl.pending = (packed_nav_cmd_t) command.f.arg;
    }
    else
    {
        /* frame_unpack_command() lets no other command through. */
    }
}

/*!
 * @brief Handle one event from the queue.
 *
 * @param[in] event  The event.
 */
static void
controller_handle_event (packed_controller_event_t event)
{
    telemetry_forward_event(event);

    switch (event.f.type)
    {
        case EVT_BARCODE:
            controller_handle_barcode(event);
        break;

        case EVT_HUMP:
        {
            packed_hump_result_t hump      = { .raw = event.f.payload };
            uint32_t             peak_mm   = hump.f.peak_mm;
            uint32_t             length_mm = hump.f.length_4mm * 4u;
            uint32_t             tilt      = hump.f.max_tilt;
            uint32_t             highest;

            if (peak_mm > g_ctrl.max_hump_mm)
            {
                /* Cast: peak_mm is an 8-bit field. */
                g_ctrl.max_hump_mm = (uint8_t) peak_mm;
            }

            highest = g_ctrl.max_hump_mm;

            printf("HUMP %s peak %" PRIu32 " mm, length %" PRIu32
                   " mm, max %s %" PRIu32 " deg, highest this run %" PRIu32
                   " mm\n",
                   (0u != hump.f.one_wheel) ? "(one wheel, side ramp)"
                                            : "(both wheels)",
                   peak_mm, length_mm,
                   (0u != hump.f.one_wheel) ? "roll" : "pitch", tilt,
                   highest);
            controller_publish_status();

            if (STATE_IDLE == g_ctrl.state)
            {
                ui_beep(1u, 300u, 2000u);    /* Hand test: easy to hear.  */
            }
            else
            {
                ui_beep(2u, 60u, 3000u);     /* Short: the car is moving. */
            }
        }
        break;

        case EVT_COLLISION:
            if ((STATE_FOLLOW == g_ctrl.state) || (STATE_LOST == g_ctrl.state))
            {
                controller_stop(STOP_COLLISION);
            }
        break;

        case EVT_JUNCTION:
            if (STATE_FOLLOW == g_ctrl.state)
            {
                controller_handle_junction();
            }
        break;

        case EVT_REMOTE_CMD:
            controller_handle_remote(event);
        break;

        case EVT_SERVO_TEST:
            if (STATE_IDLE == g_ctrl.state)
            {
                /* Cast: the payload is an 8-bit angle + 128 (0..255). */
                int32_t angle = (int32_t) (event.f.payload & SERVO_TEST_MASK)
                                - SERVO_TEST_OFFSET;

                scanner_point(angle);
                printf("SERVO at %" PRId32 " deg (+ = left; the scan uses "
                       "%d..%d)\nSERVO END\n", angle, SCAN_START_DEG,
                       SCAN_STOP_DEG);
            }
            else
            {
                printf("SERVO TEST ignored: only while IDLE\nSERVO END\n");
            }
        break;

        case EVT_SCAN_TEST:
            g_ctrl.scan_test = (STATE_IDLE == g_ctrl.state);

            if (!g_ctrl.scan_test)
            {
                printf("SCAN TEST ignored: only while IDLE\nSCAN END\n");
            }
        break;

        case EVT_TEST_DRIVE:
            g_ctrl.test_drive = (STATE_IDLE == g_ctrl.state);
            printf("TEST DRIVE %s\n", g_ctrl.test_drive
                   ? "starting: 3 beeps, then 35 cm straight ahead"
                   : "ignored: only while IDLE");
        break;

        default:
            /* EVT_NONE or unknown: nothing to do. */
        break;
    }
}

/*!
 * @brief IDLE: blink, and react to button taps/holds or a remote START.
 *
 * @param[in] go_press   What the GO button did.
 * @param[in] cal_press  What the CAL button did.
 */
static void
controller_state_idle (ui_press_t go_press, ui_press_t cal_press)
{
    line_logic_calib_t cal_copy;
    bool               b_calibrated = line_get_calibration(&cal_copy);

    /* LED 1 blinks the idle colour; LED 2 shows the barcode sensor:
     * white = it sees white, red = it sees a black bar.
     */
    ui_blink_with(b_calibrated ? UI_YELLOW : UI_RED, BLINK_IDLE_MS,
                  barcode_sensor_dark() ? UI_RED : UI_WHITE);

    if ((ui_button_pressed(UI_BUTTON_GO)) && (ui_button_pressed(UI_BUTTON_CAL)))
    {
        /* Both buttons together: barcode test drive, once both are let go
         * (a held button would stop it at once).
         */
        ui_beep(1u, 80u, 2500u);
        controller_wait_released();
        controller_test_drive();
    }
    else if (UI_PRESS_SHORT == cal_press)
    {
        controller_calibrate_line();
    }
    else if (UI_PRESS_LONG == cal_press)
    {
        controller_calibrate_motion();
    }
    else if (UI_PRESS_LONG == go_press)
    {
        controller_motor_check();
    }
    else if (g_ctrl.test_drive)
    {
        g_ctrl.test_drive = false;
        controller_test_drive();
    }
    else if (g_ctrl.scan_test)
    {
        g_ctrl.scan_test = false;
        controller_scan_test();
    }
    else if ((UI_PRESS_SHORT == go_press) || (g_ctrl.remote_start))
    {
        g_ctrl.remote_start = false;
        gb_stop_now         = false;   /* An old STOP must not abort. */

        if (b_calibrated)
        {
            controller_start();
        }
        else
        {
            ui_beep(3u, 80u, 600u);
        }
    }
    else
    {
        /* Nothing pressed. */
    }
}

/*!
 * @brief Hold straight through a line crossing until past it.
 *
 * @param[in] line  The line status.
 * @param[in] base  The current base speed.
 *
 * @return true while holding straight (the motion is already commanded).
 */
static bool
controller_hold_through_crossing (packed_line_status_t line, float32_t base)
{
    float32_t distance = motion_distance_mm();
    bool      b_cross  = (0u != line.f.crossing);
    bool      b_hold   = true;

    if (!g_ctrl.crossing)
    {
        if (b_cross)
        {
            g_ctrl.crossing          = true;
            g_ctrl.crossing_clearing = false;
            g_ctrl.crossing_from     = distance;
        }
        else
        {
            b_hold = false;
        }
    }
    else if (b_cross)
    {
        g_ctrl.crossing_clearing = false;
    }
    else if (!g_ctrl.crossing_clearing)
    {
        g_ctrl.crossing_clearing   = true;
        g_ctrl.crossing_clear_from = distance;
    }
    else
    {
        /* Still clearing the crossing. */
    }

    if (b_hold)
    {
        bool b_cleared = (g_ctrl.crossing_clearing)
                         && ((distance - g_ctrl.crossing_clear_from)
                             >= JUNCTION_CLEAR_MM);
        bool b_too_far = ((distance - g_ctrl.crossing_from)
                          >= CROSSING_MAX_MM);

        if (b_cleared || b_too_far)
        {
            controller_end_crossing();
            b_hold = false;
        }
        else
        {
            /* Cast: speeds are at most a few hundred mm/s. */
            motion_command(MOTION_SPEED, (int16_t) base, (int16_t) base);
        }
    }

    return (b_hold);
}

/*!
 * @brief FOLLOW: obstacle and stall checks (pick-up: controller_task),
 * crossings, then
 * proportional steering.
 */
static void
controller_state_follow (void)
{
    packed_line_status_t     line     = line_get_status();
    packed_obstacle_status_t obstacle = scanner_get_status();
    packed_imu_status_t      imu      = imu_get_status();
    packed_motion_status_t   motion   = motion_get_status();
    bool                     b_ramp   = (0u != imu.f.on_ramp);
    bool                     b_busy   = false;

    if (!g_ctrl.obstacle_paused)
    {
        ui_show(UI_GREEN);
    }

    if (0u != obstacle.f.blocked)
    {
        motion_stop();
        b_busy = true;

        if ((0 != AVOID_ENABLED) && (motion_is_calibrated()))
        {
            controller_set_state(STATE_AVOID, STOP_NONE);
        }
        else if (!g_ctrl.obstacle_paused)
        {
            g_ctrl.obstacle_paused = true;
            ui_show(UI_PURPLE);
            ui_beep(1u, 150u, 1200u);
        }
        else
        {
            /* Paused: wait until the way is clear. */
        }
    }
    else if (g_ctrl.obstacle_paused)
    {
        g_ctrl.obstacle_paused = false;
        ui_show(UI_GREEN);
    }
    else
    {
        /* No obstacle. */
    }

    if ((!b_busy)
        && ((0u != motion.f.left_stall) || (0u != motion.f.right_stall)))
    {
        controller_stop(STOP_STALL);
        b_busy = true;
    }

    if (!b_busy)
    {
        float32_t base = controller_tuned(barcode_busy() ? BARCODE_SPEED_MM_S
                                                         : FOLLOW_SPEED_MM_S);

        if (b_ramp)
        {
            base *= RAMP_SPEED_FACTOR;     /* More time to straighten up. */
        }

        if (controller_hold_through_crossing(line, base))
        {
            /* Holding straight through a crossing (already commanded). */
        }
        else if ((0u != line.f.lost) && (barcode_busy()))
        {
            /* Reading a barcode: carry on straight. A search spin would
             * sweep the sensor across the bars; search after the barcode.
             * Casts: speeds are at most a few hundred mm/s.
             */
            motion_command(MOTION_SPEED, (int16_t) base, (int16_t) base);
        }
        else if (0u != line.f.lost)
        {
            controller_enter_lost(line);
        }
        else
        {
            controller_steer(line, base);
        }
    }
}

/*!
 * @brief Proportional steering toward the line (FOLLOW).
 *
 * @param[in] line  The line status.
 * @param[in] base  The base speed after ramp scaling.
 */
static void
controller_steer (packed_line_status_t line, float32_t base)
{
    float32_t raw   = line_status_error(line);
    float32_t error = g_ctrl.last_error
                      + (STEER_FILTER * (raw - g_ctrl.last_error));
    float32_t size  = fabsf(error);
    float32_t speed = base * (1.0f - (CORNER_SLOWDOWN * size)); /* Corners. */
    float32_t correction;
    float32_t limit;

    if (size > SHARP_CORNER_START)
    {
        /* Sharp curve: slower, so the same steering turns tighter. */
        float32_t depth = fminf((size - SHARP_CORNER_START)
                                / (1.0f - SHARP_CORNER_START), 1.0f);

        speed *= 1.0f - ((1.0f - SHARP_CORNER_MIN) * depth);
    }

    /* Gentle near the centre (straights stay calm), stronger far off-centre
     * (corners): KP2 x error x |error| grows with the square.
     */
    correction = controller_tuned((STEER_KP * error)
                                  + (STEER_KP2 * error * size)
                                  + (STEER_KD * (error - g_ctrl.last_error)));
    limit      = STEER_MAX_FRAC * speed;
    correction = fmaxf(fminf(correction, limit), -limit);

    if (barcode_busy())
    {
        correction *= BARCODE_STEER_FACTOR;   /* Calm over the bars. */
    }
    g_ctrl.last_error = error;
    /* Casts: speeds are at most a few hundred mm/s. */
    motion_command(MOTION_SPEED, (int16_t) (speed - correction),
                   (int16_t) (speed + correction));
}

/*!
 * @brief The line is lost: remember where, then start the bounded search.
 *
 * @param[in] line  The line status (which side the line was last seen).
 */
static void
controller_enter_lost (packed_line_status_t line)
{
    g_ctrl.lost_since_ms = controller_now_ms();
    motion_get_counts(&g_ctrl.lost_left_start, &g_ctrl.lost_right_start);
    g_ctrl.search_dir  = (0u != line.f.last_side) ? 1 : -1;
    g_ctrl.search_back = false;
    controller_set_state(STATE_LOST, STOP_NONE);
}

/*!
 * @brief LOST: a bounded sweep toward where the line was last seen, then
 * back through the start to the other side, then give up.
 *
 * (An open-ended spin could find the line facing backwards: a U-turn.)
 */
static void
controller_state_lost (void)
{
    packed_line_status_t line = line_get_status();

    ui_show(UI_CYAN);

    if ((line.f.edge >= EDGE_BLACK_LEVEL)
             || (line.f.center >= EDGE_BLACK_LEVEL))
    {
        line_request_reset();
        g_ctrl.last_error = 0.0f;
        controller_set_state(STATE_FOLLOW, STOP_NONE);
    }
    else
    {
        int32_t   left;
        int32_t   right;
        float32_t mm_per_count;
        float32_t track_width_mm;
        float32_t moved;
        float32_t toward;
        bool      b_give_up;

        motion_get_counts(&left, &right);
        motion_get_calibration(&mm_per_count, &track_width_mm);
        /* Cast: count differences to float. */
        moved  = ((float32_t) (right - g_ctrl.lost_right_start))
                 - ((float32_t) (left - g_ctrl.lost_left_start));
        /* Degrees turned toward the first side (+ = toward it). */
        toward = ((((moved * mm_per_count) / track_width_mm) * RAD2DEG)
                  * g_ctrl.search_dir);

        if ((!g_ctrl.search_back) && (toward >= SEARCH_MAX_DEG))
        {
            g_ctrl.search_back = true;
        }

        b_give_up = ((g_ctrl.search_back) && ((-toward) >= SEARCH_MAX_DEG))
                    || ((controller_now_ms() - g_ctrl.lost_since_ms)
                        > (LOST_TIMEOUT_FACTOR * LOST_TIMEOUT_MS));

        if (b_give_up)
        {
            controller_stop(STOP_LINE_LOST);
        }
        else
        {
            float32_t direction = g_ctrl.search_dir
                                  * (g_ctrl.search_back ? -1.0f : 1.0f);
            float32_t turn      = controller_tuned(SEARCH_SPEED_MM_S)
                                  * direction;

            /* Casts: |turn| is at most a few hundred mm/s. + = spin left. */
            motion_command(MOTION_SPEED, (int16_t) -turn, (int16_t) turn);
        }
    }
}

/*!
 * @brief AVOID: scan the obstacle, then drive around it.
 */
static void
controller_state_avoid (void)
{
    obstacle_profile_detail_t detail;
    packed_obstacle_profile_t profile;

    ui_show(UI_PURPLE);
    profile = scanner_scan(&detail);
    controller_report_scan(profile, &detail);

    if (0u == profile.f.valid)
    {
        controller_set_state(STATE_FOLLOW, STOP_NONE);   /* Gone: continue. */
    }
    else if ((0u != profile.f.left_blocked)
             && (0u != profile.f.right_blocked))
    {
        controller_stop(STOP_BYPASS_FAILED);             /* No room. */
    }
    else if (scanner_bypass(&profile, &detail, controller_abort_requested))
    {
        barcode_cancel();          /* Line crossings on the way back. */
        controller_end_crossing();
        controller_set_state(STATE_FOLLOW, STOP_NONE);
    }
    else
    {
        controller_stop(STOP_BYPASS_FAILED);
    }
}

/*!
 * @brief STOPPED: any button or a remote START returns to IDLE.
 *
 * @param[in] go_press   What the GO button did.
 * @param[in] cal_press  What the CAL button did.
 */
static void
controller_state_stopped (ui_press_t go_press, ui_press_t cal_press)
{
    if ((UI_PRESS_NONE != go_press) || (UI_PRESS_NONE != cal_press)
        || (g_ctrl.remote_start))
    {
        g_ctrl.remote_start = false;
        controller_set_state(STATE_IDLE, STOP_NONE);
    }
}

/*!
 * @brief The controller task: events, then the current state, every
 * CONTROL_PERIOD_MS.
 *
 * @param[in] p_arg  Unused.
 */
static void
controller_task (void * p_arg)
{
    TickType_t last_wake;

    (void) p_arg;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        ui_press_t go_press;
        ui_press_t cal_press;
        uint32_t   raw;
        bool       b_driving;
        bool       b_moving;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
        go_press  = ui_button_update(UI_BUTTON_GO);
        cal_press = ui_button_update(UI_BUTTON_CAL);

        while (pdTRUE == xQueueReceive(gh_events, &raw, 0u))
        {
            packed_controller_event_t event = { .raw = raw };

            controller_handle_event(event);
        }

        b_driving = (STATE_FOLLOW == g_ctrl.state)
                    || (STATE_LOST == g_ctrl.state);
        b_moving  = (b_driving) || (STATE_AVOID == g_ctrl.state);

        if (b_moving && (controller_picked_up()))
        {
            controller_stop(STOP_PICKED_UP);
        }
        else if (b_driving && (controller_abort_requested()))
        {
            controller_stop(STOP_USER);
        }
        else
        {
            switch (g_ctrl.state)
            {
                case STATE_IDLE:
                    controller_state_idle(go_press, cal_press);
                break;

                case STATE_FOLLOW:
                    controller_state_follow();
                break;

                case STATE_LOST:
                    controller_state_lost();
                break;

                case STATE_AVOID:
                    controller_state_avoid();
                break;

                case STATE_STOPPED:
                    controller_state_stopped(go_press, cal_press);
                break;

                default:
                    /* CALIBRATING only happens inside a blocking call. */
                break;
            }
        }

        controller_publish_status();

        /* After a long blocking action (calibration, scan, turn) restart
         * the period instead of letting vTaskDelayUntil "catch up" with a
         * burst of loops.
         */
        if ((xTaskGetTickCount() - last_wake)
            > pdMS_TO_TICKS(CONTROL_PERIOD_MS))
        {
            last_wake = xTaskGetTickCount();
        }
    }
}

/*** end of file ***/
