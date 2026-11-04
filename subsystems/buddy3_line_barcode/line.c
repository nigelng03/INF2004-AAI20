/** @file line.c
 *
 * @brief Buddy 3: the line task, the shared ADC and the line calibration.
 */

#include "line.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "config.h"
#include "controller.h"
#include "faults.h"
#include "motion.h"
#include "hardware/adc.h"

#define ADC_FIRST_GPIO     26u     /* GP26..GP28 = ADC0..ADC2. */
#define ADC_SAMPLES        2u      /* Average two conversions. */
#define ERROR_FULL_SCALE   15.0f
#define LINE_STACK_WORDS   1024u

static volatile uint32_t g_status;           /* packed_line_status_t.      */
static SemaphoreHandle_t gh_adc_mutex;       /* ADC: line task + console.  */
static SemaphoreHandle_t gh_cal_mutex;       /* The calibration struct.    */
static line_logic_calib_t g_cal;
static volatile bool     gb_cal_changed;
static volatile bool     gb_reset_requested;

static void     line_task(void * p_arg);
static uint32_t line_now_ms(void);

/*!
 * @brief Set up the ADC pins and the mutexes.
 */
void
line_init (void)
{
    adc_init();
    adc_gpio_init(LINE_EDGE_GP);
    adc_gpio_init(LINE_CENTER_GP);
    adc_gpio_init(LINE_OUTER_GP);
    gh_adc_mutex = xSemaphoreCreateMutex();
    gh_cal_mutex = xSemaphoreCreateMutex();
    configASSERT((NULL != gh_adc_mutex) && (NULL != gh_cal_mutex));
    line_logic_calib_begin(&g_cal);
}

/*!
 * @brief Start the line task.
 */
void
line_start_task (void)
{
    BaseType_t result = xTaskCreate(line_task, "line", LINE_STACK_WORDS,
                                    NULL, PRIO_LINE, NULL);

    configASSERT(pdPASS == result);
}

/*!
 * @brief The latest published line status.
 *
 * @return The packed status.
 */
packed_line_status_t
line_get_status (void)
{
    packed_line_status_t status;

    status.raw = packed_read(&g_status);

    return (status);
}

/*!
 * @brief The steering error as a signed whole number.
 *
 * @param[in] status  A line status.
 *
 * @return -15..+15 (+ = line to the left).
 */
int32_t
line_status_error_raw (packed_line_status_t status)
{
    return (packed_sign_extend(status.f.error, LINE_ERROR_BITS));
}

/*!
 * @brief The steering error scaled to -1..+1.
 *
 * @param[in] status  A line status.
 *
 * @return -1..+1 (+ = line to the left).
 */
float32_t
line_status_error (packed_line_status_t status)
{
    float32_t error = line_status_error_raw(status);

    return (error / ERROR_FULL_SCALE);
}

/*!
 * @brief Read the three IR sensors (thread-safe ADC access).
 *
 * @param[out] p_raw  LINE_LOGIC_SENSORS raw 12-bit values.
 */
void
line_read_raw (uint16_t * p_raw)
{
    static uint8_t const pins[LINE_LOGIC_SENSORS] =
    {
        LINE_EDGE_GP, LINE_CENTER_GP, LINE_OUTER_GP
    };

    (void) xSemaphoreTake(gh_adc_mutex, portMAX_DELAY);

    for (uint32_t sensor = 0u; sensor < LINE_LOGIC_SENSORS; sensor++)
    {
        uint32_t sum = 0u;

        adc_select_input(pins[sensor] - ADC_FIRST_GPIO);

        for (uint32_t sample = 0u; sample < ADC_SAMPLES; sample++)
        {
            sum += adc_read();
        }

        /* Cast: the average of 12-bit samples fits 16 bits. */
        p_raw[sensor] = (uint16_t) (sum / ADC_SAMPLES);
    }

    (void) xSemaphoreGive(gh_adc_mutex);
}

/*!
 * @brief Read the barcode (outer) sensor once (thread-safe ADC access).
 *
 * @return The raw 12-bit value (black = high).
 */
uint16_t
line_read_outer (void)
{
    uint16_t value;

    (void) xSemaphoreTake(gh_adc_mutex, portMAX_DELAY);
    adc_select_input(LINE_OUTER_GP - ADC_FIRST_GPIO);
    value = adc_read();
    (void) xSemaphoreGive(gh_adc_mutex);

    return (value);
}

/*!
 * @brief Use a new calibration (the line task picks it up next update).
 *
 * @param[in] p_cal  The calibration.
 */
void
line_apply_calibration (line_logic_calib_t const * p_cal)
{
    (void) xSemaphoreTake(gh_cal_mutex, portMAX_DELAY);
    g_cal          = *p_cal;
    gb_cal_changed = true;
    (void) xSemaphoreGive(gh_cal_mutex);
}

/*!
 * @brief Copy the current calibration.
 *
 * @param[out] p_cal  Receives the calibration.
 *
 * @return true if the line sensors are calibrated.
 */
bool
line_get_calibration (line_logic_calib_t * p_cal)
{
    (void) xSemaphoreTake(gh_cal_mutex, portMAX_DELAY);
    *p_cal = g_cal;
    (void) xSemaphoreGive(gh_cal_mutex);

    return (p_cal->calibrated);
}

/*!
 * @brief Ask the line task to forget its steering history.
 */
void
line_request_reset (void)
{
    gb_reset_requested = true;      /* Single bool store: atomic. */
}

/*!
 * @brief The line task: read, decide, publish, every CONTROL_PERIOD_MS.
 *
 * @param[in] p_arg  Unused.
 */
static void
line_task (void * p_arg)
{
    line_logic_t       logic;
    line_logic_calib_t cal;
    uint32_t           now_ms;
    TickType_t         last_wake;

    (void) p_arg;
    (void) line_get_calibration(&cal);
    now_ms = line_now_ms();
    line_logic_init(&logic, &cal, now_ms);
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        uint16_t             raw[LINE_LOGIC_SENSORS];
        packed_line_status_t status;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
        now_ms = line_now_ms();

        if (gb_cal_changed)
        {
            (void) xSemaphoreTake(gh_cal_mutex, portMAX_DELAY);
            cal            = g_cal;
            gb_cal_changed = false;
            (void) xSemaphoreGive(gh_cal_mutex);
            line_logic_init(&logic, &cal, now_ms);
        }

        if (gb_reset_requested)
        {
            gb_reset_requested = false;
            line_logic_reset(&logic, now_ms);
        }

        line_read_raw(raw);
        status = line_logic_update(&logic, raw, now_ms, motion_distance_mm(),
                                   NULL);
        packed_publish(&g_status, status.raw);

        if (0u != status.f.junction)
        {
            /* One-shot: sent as an event so the controller can't miss it. */
            packed_controller_event_t event = { .raw = 0u };

            event.f.type = EVT_JUNCTION;
            (void) controller_post_event(event);
        }

        faults_assign(FAULT_LINE_LOST, (0u != status.f.lost));
        faults_assign(FAULT_OFF_TRACK, (0u != status.f.off_track));
    }
}

/*!
 * @brief Milliseconds since the scheduler started.
 *
 * @return The FreeRTOS tick count in ms.
 */
static uint32_t
line_now_ms (void)
{
    /* Cast: TickType_t is 32-bit here (configUSE_16_BIT_TICKS 0). */
    return ((uint32_t) (xTaskGetTickCount() * portTICK_PERIOD_MS));
}

/*** end of file ***/
