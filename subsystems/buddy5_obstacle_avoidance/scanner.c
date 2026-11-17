/** @file scanner.c
 *
 * @brief Buddy 5: echo ISR, calm servo, obstacle watch task, profiling scan
 * and the bypass manoeuvre.
 */

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include "scanner.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "config.h"
#include "faults.h"
#include "gpio_irq.h"
#include "line.h"
#include "motion.h"
#include "obstacle_profile.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"

#define ECHO_WIDTH_MAX      0xFFFFu   /* 16 bits: up to 65 ms.          */
#define US_PER_CM_ROUND     58u       /* Echo us per cm of distance.    */
#define US_PER_MS           1000u
#define PING_EXTRA_MS       3u        /* Echo starts ~0.5 ms late.      */
#define TRIGGER_PULSE_US    10u
#define NO_ECHO_LIMIT       10u       /* Pings with no pulse = fault.   */
#define COUNTER_MAX         255u
#define CLEAR_TO_RESUME     2u
#define WATCH_EXTRA_CM      30u       /* Watch range beyond the trigger. */
#define SERVO_RANGE_DEG     90
#define SERVO_SPAN_DEG      180
#define SERVO_PWM_CLKDIV    125.0f    /* 125 MHz / 125 = 1 MHz tick.    */
#define SERVO_PWM_WRAP      19999u    /* 20 ms period (50 Hz).          */
#define SCAN_POINTS_MAX     32u
#define SAMPLES_PER_ANGLE   3u
#define ECHO_WAIT_MS        5u
#define SAMPLE_GAP_MS       40u
#define LINE_SEEN_LEVEL     7u        /* LINE_SEEN 0.45 of 15.          */
#define CM_TO_MM            10.0f
#define DEG_TO_RAD          0.017453293f
#define SCANNER_STACK_WORDS 1024u

static volatile uint32_t     g_status;       /* packed_obstacle_status_t. */
static volatile uint32_t     g_rise_us;      /* ISR only.                 */
static TaskHandle_t volatile gh_waiter;      /* Task waiting for an echo. */
static SemaphoreHandle_t     gh_us_mutex;
static volatile bool         gb_scanning;
static int32_t               g_servo_angle;  /* Controller task only.     */
static uint8_t               g_no_rise_count;
static obstacle_profile_point_t g_last_points[SCAN_POINTS_MAX]; /* Ctrl. */
static uint8_t               g_last_count;   /* Controller task only.     */

static uint16_t scanner_ping_locked(uint16_t max_cm);
static void     scanner_echo_isr(uint gpio, uint32_t events);
static void     scanner_servo_write(int32_t degrees);
static int32_t  scanner_abs(int32_t value);
static void     scanner_task(void * p_arg);
static uint16_t scanner_measure_at(int32_t degrees);
static bool     scanner_line_seen(void);
static bool     scanner_too_close(void);
static bool     scanner_drive_clear(float32_t distance_mm, float32_t speed,
                                    motion_abort_fn_t p_abort);

/*!
 * @brief Set up the trigger/echo pins, the echo ISR, the servo and mutex.
 */
void
scanner_init (void)
{
    uint slice = pwm_gpio_to_slice_num(SERVO_GP);

    gpio_init(TRIG_GP);
    gpio_set_dir(TRIG_GP, GPIO_OUT);
    gpio_put(TRIG_GP, false);
    gpio_init(ECHO_GP);
    gpio_set_dir(ECHO_GP, GPIO_IN);
    gpio_irq_attach(ECHO_GP, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                    scanner_echo_isr);

    gpio_set_function(SERVO_GP, GPIO_FUNC_PWM);
    pwm_set_clkdiv(slice, SERVO_PWM_CLKDIV);
    pwm_set_wrap(slice, SERVO_PWM_WRAP);
    pwm_set_enabled(slice, true);
    scanner_servo_write(0);                     /* One-off at start-up. */

    gh_us_mutex = xSemaphoreCreateMutex();
    configASSERT(NULL != gh_us_mutex);
}

/*!
 * @brief Start the obstacle watch task.
 */
void
scanner_start_task (void)
{
    BaseType_t result = xTaskCreate(scanner_task, "scanner",
                                    SCANNER_STACK_WORDS, NULL, PRIO_SCANNER,
                                    NULL);

    configASSERT(pdPASS == result);
}

/*!
 * @brief The latest published obstacle status.
 *
 * @return The packed status.
 */
packed_obstacle_status_t
scanner_get_status (void)
{
    packed_obstacle_status_t status;

    status.raw = packed_read(&g_status);

    return (status);
}

/*!
 * @brief One ping.
 *
 * @param[in] max_cm  Range to wait for.
 *
 * @return Distance in cm, or DISTANCE_NONE_CM if nothing is in range.
 */
uint16_t
scanner_ping_cm (uint16_t max_cm)
{
    uint16_t result = DISTANCE_NONE_CM;

    (void) xSemaphoreTake(gh_us_mutex, portMAX_DELAY);

    /* This sensor holds ECHO high ~200 ms after a ping that heard nothing;
     * a new ping can't start until it drops.
     */
    if (!gpio_get(ECHO_GP))
    {
        result = scanner_ping_locked(max_cm);
    }

    (void) xSemaphoreGive(gh_us_mutex);

    return (result);
}

/*!
 * @brief Turn the sensor to an angle in small, calm steps (blocks).
 *
 * @param[in] degrees  Target angle; + = left; limited to +-SERVO_LIMIT_DEG.
 */
void
scanner_point (int32_t degrees)
{
    int32_t target = degrees;

    if (target > SERVO_LIMIT_DEG)
    {
        target = SERVO_LIMIT_DEG;
    }

    if (target < -SERVO_LIMIT_DEG)
    {
        target = -SERVO_LIMIT_DEG;
    }

    while (scanner_abs(target - g_servo_angle) > SERVO_STEP_DEG)
    {
        int32_t step = (target > g_servo_angle) ? SERVO_STEP_DEG
                                                : -SERVO_STEP_DEG;

        scanner_servo_write(g_servo_angle + step);
        vTaskDelay(pdMS_TO_TICKS(SERVO_STEP_MS));
    }

    scanner_servo_write(target);
}

/*!
 * @brief Coarse sweep, then fine steps wherever neighbouring coarse
 * readings differ: an edge (echo / no echo) or a jump in distance (two
 * objects side by side) (blocks).
 *
 * @param[out] p_detail  Extents, clearances and echo edges.
 *
 * @return The obstacle profile.
 */
packed_obstacle_profile_t
scanner_scan (obstacle_profile_detail_t * p_detail)
{
    static obstacle_profile_config_t const config =
    {
        .max_range_cm  = SCAN_RANGE_CM,
        .depth_tol_cm  = OBSTACLE_DEPTH_TOL_CM,
        .jump_cm       = OBSTACLE_JUMP_CM,
        .path_deg      = OBSTACLE_PATH_DEG,
        .beam_half_deg = OBSTACLE_BEAM_HALF_DEG,
        .zone_cm       = OBSTACLE_ZONE_CM,
        .need_cm       = OBSTACLE_NEED_CM
    };
    obstacle_profile_point_t  points[SCAN_POINTS_MAX];
    packed_obstacle_profile_t profile;
    uint8_t                   count  = 0u;
    uint8_t                   coarse;

    gb_scanning = true;

    for (int32_t angle = SCAN_START_DEG; (angle <= SCAN_STOP_DEG)
         && (count < SCAN_POINTS_MAX); angle += SCAN_STEP_DEG)
    {
        /* Cast: angle is -45..45. */
        points[count].angle_deg   = (int8_t) angle;
        points[count].distance_cm = scanner_measure_at(angle);
        count++;
    }

    coarse = count;

    for (uint32_t index = 0u; (index + 1u) < coarse; index++)
    {
        uint16_t const here   = points[index].distance_cm;
        uint16_t const next   = points[index + 1u].distance_cm;
        bool const     b_here = (here <= SCAN_RANGE_CM);
        bool const     b_next = (next <= SCAN_RANGE_CM);
        /* Cast: distances 0..511 fit int32_t. */
        int32_t const  change = (int32_t) here - (int32_t) next;
        bool const     b_fill = (b_here != b_next)
                                || ((b_here) && (b_next)
                                    && (scanner_abs(change)
                                        > SCAN_FINE_SPLIT_CM));

        for (int32_t angle = points[index].angle_deg + SCAN_FINE_STEP_DEG;
             (b_fill) && (angle < points[index + 1u].angle_deg)
             && (count < SCAN_POINTS_MAX); angle += SCAN_FINE_STEP_DEG)
        {
            /* Cast: angle is -45..45. */
            points[count].angle_deg   = (int8_t) angle;
            points[count].distance_cm = scanner_measure_at(angle);
            count++;
        }
    }

    scanner_point(0);
    gb_scanning = false;
    profile     = obstacle_profile_build(points, count, &config, p_detail);

    for (uint32_t index = 0u; index < count; index++)
    {
        g_last_points[index] = points[index];   /* Sorted by the build. */
    }

    g_last_count = count;

    return (profile);
}

/*!
 * @brief The readings of the last scan (controller task only).
 *
 * @param[out] p_points   Room for the readings, right (-) to left (+).
 * @param[in]  max_count  Room in p_points.
 *
 * @return The number of readings copied.
 */
uint8_t
scanner_last_scan (obstacle_profile_point_t * p_points, uint8_t max_count)
{
    uint8_t count = (g_last_count < max_count) ? g_last_count : max_count;

    for (uint32_t index = 0u; index < count; index++)
    {
        p_points[index] = g_last_points[index];
    }

    return (count);
}

/*!
 * @brief Drive around the obstacle on the profile's side and find the line
 * again (blocks).
 *
 * @param[in] p_profile  The obstacle profile.
 * @param[in] p_detail   Its extents (sideways edge positions).
 * @param[in] p_abort    Checked during every move; may be NULL.
 *
 * @return true if the car is back on the line.
 */
bool
scanner_bypass (packed_obstacle_profile_t const * p_profile,
                obstacle_profile_detail_t const * p_detail,
                motion_abort_fn_t p_abort)
{
    bool      b_left  = (0u != p_profile->f.side_left);
    float32_t side    = b_left ? 1.0f : -1.0f;
    float32_t edge_cm = b_left ? p_detail->left_extent_cm
                               : -p_detail->right_extent_cm;
    float32_t offset  = ((edge_cm > 0.0f) ? (edge_cm * CM_TO_MM) : 0.0f)
                        + BYPASS_MARGIN_MM + CAR_HALF_WIDTH_MM;
    /* The distance is from the ultrasonic, but the car turns about its
     * rear axle: the axle must get past the obstacle's far side plus the
     * body behind it before turning back to the line.
     */
    float32_t past    = (p_profile->f.distance_cm * CM_TO_MM)
                        + OBSTACLE_DEPTH_MM + BYPASS_MARGIN_MM
                        + US_TO_AXLE_MM + CAR_REAR_OVERHANG_MM;
    float32_t speed   = BYPASS_SPEED_MM_S;
    float32_t turn_speed = BYPASS_TURN_SPEED_MM_S;
    /* Out and back at BYPASS_ANGLE_DEG (45 by default, not 90: 10 Nov the
     * square detour went far off the track). The diagonal reaches the
     * sideways offset while also moving forward that much / tan(angle).
     */
    float32_t angle   = BYPASS_ANGLE_DEG;
    float32_t sine    = sinf(angle * DEG_TO_RAD);
    float32_t ahead   = fmaxf(past - (offset * (cosf(angle * DEG_TO_RAD)
                                                / sine)), 0.0f);
    bool      b_ok;

    b_ok = motion_turn(angle * side, turn_speed, p_abort);

    if (b_ok)
    {
        b_ok = scanner_drive_clear(offset / sine, speed, p_abort);
    }

    if (b_ok)
    {
        b_ok = motion_turn(-angle * side, turn_speed, p_abort);
    }

    if (b_ok)
    {
        b_ok = scanner_drive_clear(ahead, speed, p_abort);
    }

    if (b_ok)
    {
        b_ok = motion_turn(-angle * side, turn_speed, p_abort);
    }

    if (b_ok)
    {
        b_ok = motion_drive_until(scanner_line_seen, speed,
                                  (offset + REACQUIRE_MAX_MM) / sine,
                                  p_abort);
    }

    if (b_ok)
    {
        /* The sensors are SENSOR_TO_AXLE_MM ahead of the axle along the
         * heading, so driving that far puts the axle on the line at any
         * angle; then turn back until the sensors find the line (a fixed
         * turn left them beside it, 10 Nov). Not found by the end of the
         * turn: still return true, the line search takes over.
         */
        (void) motion_drive_distance(SENSOR_TO_AXLE_MM, speed, p_abort);
        (void) motion_turn_until(BYPASS_ALIGN_MAX_DEG * side,
                                 BYPASS_ALIGN_MIN_DEG * (angle / 90.0f),
                                 turn_speed, scanner_line_seen, p_abort);
        b_ok = (NULL == p_abort) || (!p_abort());
    }

    return (b_ok);
}

/*!
 * @brief Something closer than BYPASS_TOO_CLOSE_CM straight ahead?
 *
 * @return true if the car would hit it.
 */
static bool
scanner_too_close (void)
{
    packed_obstacle_status_t status = scanner_get_status();

    /* Not OBSTACLE_MIN_CM here: on 17 Nov the obstacle read 7-9 cm. */
    return ((status.f.distance_cm > 0u)
            && (status.f.distance_cm < BYPASS_TOO_CLOSE_CM));
}

/*!
 * @brief Drive straight for a detour leg, but stop rather than hit
 * something (2026-11-17: the car drove into the obstacle).
 *
 * @param[in] distance_mm  The leg.
 * @param[in] speed        Speed in mm/s.
 * @param[in] p_abort      Checked while driving; may be NULL.
 *
 * @return true if the whole leg was driven.
 */
static bool
scanner_drive_clear (float32_t distance_mm, float32_t speed,
                     motion_abort_fn_t p_abort)
{
    bool const b_blocked = motion_drive_until(scanner_too_close, speed,
                                              distance_mm, p_abort);

    if (b_blocked)
    {
        printf("BYPASS stopped: something %u cm ahead\n",
               (unsigned int) BYPASS_TOO_CLOSE_CM);
    }

    return ((!b_blocked) && ((NULL == p_abort) || (!p_abort())));
}

/*!
 * @brief One ping; the caller holds the ultrasonic mutex.
 *
 * @param[in] max_cm  Range to wait for.
 *
 * @return Distance in cm, or DISTANCE_NONE_CM if nothing is in range.
 */
static uint16_t
scanner_ping_locked (uint16_t max_cm)
{
    uint16_t   result = DISTANCE_NONE_CM;
    uint32_t   width  = 0u;
    TickType_t wait   = pdMS_TO_TICKS(((max_cm * US_PER_CM_ROUND)
                                       / US_PER_MS) + PING_EXTRA_MS);
    bool       b_got;

    (void) xTaskNotifyStateClear(NULL);
    gh_waiter = xTaskGetCurrentTaskHandle();
    gpio_put(TRIG_GP, true);
    busy_wait_us_32(TRIGGER_PULSE_US);
    gpio_put(TRIG_GP, false);
    b_got     = (pdTRUE == xTaskNotifyWait(0u, UINT32_MAX, &width, wait));
    gh_waiter = NULL;

    if (b_got && (width > 0u))
    {
        uint32_t distance_cm = width / US_PER_CM_ROUND;

        if (distance_cm <= max_cm)
        {
            /* Cast: distance_cm <= max_cm, a uint16_t. */
            result = (uint16_t) distance_cm;
        }

        g_no_rise_count = 0u;
    }
    else if (!gpio_get(ECHO_GP))
    {
        /* No echo pulse at all. */
        g_no_rise_count = (g_no_rise_count < COUNTER_MAX)
                          ? (g_no_rise_count + 1u) : COUNTER_MAX;
    }
    else
    {
        g_no_rise_count = 0u;                   /* Long pulse: alive. */
    }

    faults_assign(FAULT_NO_ECHO, (g_no_rise_count >= NO_ECHO_LIMIT));

    return (result);
}

/*!
 * @brief ECHO edge: note the rise, send the pulse width on the fall.
 *
 * @param[in] gpio    Unused (only the echo pin is registered).
 * @param[in] events  GPIO_IRQ_EDGE_RISE or GPIO_IRQ_EDGE_FALL.
 */
static void
scanner_echo_isr (uint gpio, uint32_t events)
{
    uint32_t     now_us = time_us_32();
    TaskHandle_t waiter = gh_waiter;

    (void) gpio;

    if (0u != (events & GPIO_IRQ_EDGE_RISE))
    {
        g_rise_us = now_us;
    }
    else if (NULL != waiter)
    {
        uint32_t   width   = now_us - g_rise_us;
        BaseType_t b_woken = pdFALSE;

        if (width > ECHO_WIDTH_MAX)
        {
            width = ECHO_WIDTH_MAX;
        }

        (void) xTaskNotifyFromISR(waiter, width, eSetValueWithOverwrite,
                                  &b_woken);
        portYIELD_FROM_ISR(b_woken);
    }
    else
    {
        /* A falling edge nobody is waiting for: ignore it. */
    }
}

/*!
 * @brief Set the servo pulse for an angle (no smoothing).
 *
 * @param[in] degrees  Angle; + = left; limited to +-90.
 */
static void
scanner_servo_write (int32_t degrees)
{
    int32_t angle = degrees;
    int32_t pulse_us;

    g_servo_angle = degrees;

    if (0 != SERVO_REVERSED)
    {
        angle = -angle;
    }

    if (angle > SERVO_RANGE_DEG)
    {
        angle = SERVO_RANGE_DEG;
    }

    if (angle < -SERVO_RANGE_DEG)
    {
        angle = -SERVO_RANGE_DEG;
    }

    pulse_us = SERVO_MIN_US + (((angle + SERVO_RANGE_DEG)
                                * (SERVO_MAX_US - SERVO_MIN_US))
                               / SERVO_SPAN_DEG);
    /* Cast: 500..2500 us; with a 1 MHz PWM tick, level = microseconds. */
    pwm_set_gpio_level(SERVO_GP, (uint16_t) pulse_us);
}

/*!
 * @brief Absolute value.
 *
 * @param[in] value  The value (not INT32_MIN).
 *
 * @return |value|.
 */
static int32_t
scanner_abs (int32_t value)
{
    return ((value < 0) ? -value : value);
}

/*!
 * @brief The obstacle watch task: ping, debounce, publish.
 *
 * @param[in] p_arg  Unused.
 */
static void
scanner_task (void * p_arg)
{
    uint8_t    near_count  = 0u;
    uint8_t    clear_count = 0u;
    uint8_t    seq         = 0u;
    bool       b_blocked   = false;
    TickType_t last_wake;

    (void) p_arg;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PING_PERIOD_MS));

        if (gb_scanning)
        {
            near_count  = 0u;
            clear_count = 0u;
            b_blocked   = false;
        }
        else
        {
            uint16_t distance = scanner_ping_cm(OBSTACLE_TRIGGER_CM
                                                + WATCH_EXTRA_CM);
            bool     b_echo   = (DISTANCE_NONE_CM != distance);
            bool     b_close;
            packed_obstacle_status_t status = { .raw = 0u };

            if (b_blocked)
            {
                /* Stay stopped while anything is near, however close. */
                b_close = b_echo && (distance < (OBSTACLE_TRIGGER_CM
                                                 + OBSTACLE_RESUME_MARGIN_CM));
            }
            else
            {
                /* Very close echoes while driving = the car seeing itself. */
                b_close = b_echo && (distance >= OBSTACLE_MIN_CM)
                          && (distance < OBSTACLE_TRIGGER_CM);
            }

            if (b_close)
            {
                near_count  = (near_count < COUNTER_MAX) ? (near_count + 1u)
                                                         : COUNTER_MAX;
                clear_count = 0u;
            }
            else
            {
                near_count  = 0u;
                clear_count = (clear_count < COUNTER_MAX)
                              ? (clear_count + 1u) : COUNTER_MAX;
            }

            if ((!b_blocked) && (near_count >= OBSTACLE_CONFIRM))
            {
                b_blocked = true;
            }
            else if (b_blocked && (clear_count >= CLEAR_TO_RESUME))
            {
                b_blocked = false;
            }
            else
            {
                /* No change. */
            }

            status.f.distance_cm = distance;
            status.f.blocked     = b_blocked;
            status.f.seq         = seq;
            seq++;
            packed_publish(&g_status, status.raw);
        }
    }
}

/*!
 * @brief Point the sensor and take the median of up to 3 pings.
 *
 * @param[in] degrees  The angle to measure at.
 *
 * @return The median distance in cm, or DISTANCE_NONE_CM.
 */
static uint16_t
scanner_measure_at (int32_t degrees)
{
    uint16_t readings[SAMPLES_PER_ANGLE];
    uint32_t count  = 0u;
    uint16_t result = DISTANCE_NONE_CM;

    scanner_point(degrees);
    vTaskDelay(pdMS_TO_TICKS(SERVO_SETTLE_MS));

    for (uint32_t sample = 0u; sample < SAMPLES_PER_ANGLE; sample++)
    {
        uint16_t distance;

        while (gpio_get(ECHO_GP))
        {
            vTaskDelay(pdMS_TO_TICKS(ECHO_WAIT_MS));
        }

        distance = scanner_ping_cm(SCAN_RANGE_CM);

        /* Skip "no echo" and the car's own bracket. */
        if ((DISTANCE_NONE_CM != distance) && (distance >= OBSTACLE_MIN_CM))
        {
            readings[count] = distance;
            count++;
        }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_GAP_MS));
    }

    if (count > 0u)
    {
        /* Insertion sort, then the median of up to 3. */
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
 * @brief Does either line sensor see the line (for the bypass)?
 *
 * @return true if the edge or centre sensor reads black.
 */
static bool
scanner_line_seen (void)
{
    packed_line_status_t status = line_get_status();

    return ((status.f.edge >= LINE_SEEN_LEVEL)
            || (status.f.center >= LINE_SEEN_LEVEL));
}

/*** end of file ***/
