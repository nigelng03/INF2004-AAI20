#include "line.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "config.h"
#include "controller.h"
#include "faults.h"
#include "motion.h"
#include "hardware/adc.h"

static volatile uint32_t g_status;           /* line_status_t, line task writes */
static SemaphoreHandle_t g_adc_mutex;        /* ADC: line task + calibration    */
static SemaphoreHandle_t g_cal_mutex;        /* calibration struct              */
static line_calib_t g_cal;
static volatile bool g_cal_changed;
static volatile bool g_reset_requested;

void line_init(void) {
    adc_init();
    adc_gpio_init(LINE_EDGE_GP);
    adc_gpio_init(LINE_CENTER_GP);
    adc_gpio_init(LINE_OUTER_GP);
    g_adc_mutex = xSemaphoreCreateMutex();
    g_cal_mutex = xSemaphoreCreateMutex();
    configASSERT(g_adc_mutex && g_cal_mutex);
    line_calib_begin(&g_cal);
}

void line_read_raw(uint16_t raw[3]) {
    static const uint8_t pins[3] = {LINE_EDGE_GP, LINE_CENTER_GP, LINE_OUTER_GP};
    xSemaphoreTake(g_adc_mutex, portMAX_DELAY);
    for (int i = 0; i < 3; i++) {
        adc_select_input(pins[i] - 26);        /* GP26..28 = ADC0..2 */
        uint16_t a = adc_read();
        uint16_t b = adc_read();
        raw[i] = (uint16_t)((a + b) / 2);
    }
    xSemaphoreGive(g_adc_mutex);
}

void line_apply_calibration(const line_calib_t *cal) {
    xSemaphoreTake(g_cal_mutex, portMAX_DELAY);
    g_cal = *cal;
    g_cal_changed = true;
    xSemaphoreGive(g_cal_mutex);
}

bool line_get_calibration(line_calib_t *cal) {
    xSemaphoreTake(g_cal_mutex, portMAX_DELAY);
    *cal = g_cal;
    xSemaphoreGive(g_cal_mutex);
    return cal->calibrated;
}

void line_request_reset(void) {
    g_reset_requested = true;                   /* single bool store: atomic */
}

line_status_t line_get_status(void) {
    line_status_t s;
    s.raw = packed_read(&g_status);
    return s;
}

float line_status_error(line_status_t s) {
    return (float)s.f.error / 15.0f;
}

static void line_task(void *arg) {
    (void)arg;
    line_logic_t logic;
    line_calib_t cal;
    line_get_calibration(&cal);
    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    line_logic_init(&logic, &cal, now);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
        now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (g_cal_changed) {
            xSemaphoreTake(g_cal_mutex, portMAX_DELAY);
            cal = g_cal;
            g_cal_changed = false;
            xSemaphoreGive(g_cal_mutex);
            line_logic_init(&logic, &cal, now);
        }
        if (g_reset_requested) {
            g_reset_requested = false;
            line_logic_reset(&logic, now);
        }
        uint16_t raw[3];
        line_read_raw(raw);
        line_status_t s = line_logic_update(&logic, raw, now, motion_distance_mm(), NULL);
        packed_publish(&g_status, s.raw);
        if (s.f.junction) {                     /* one-shot: send as an event so */
            controller_event_t e = { .raw = 0 }; /* the controller can't miss it  */
            e.f.type = EVT_JUNCTION;
            controller_post_event(e);
        }
        faults_assign(FAULT_LINE_LOST, s.f.lost);
        faults_assign(FAULT_OFF_TRACK, s.f.off_track);
    }
}

void line_start_task(void) {
    BaseType_t ok = xTaskCreate(line_task, "line", 1024, NULL, PRIO_LINE, NULL);
    configASSERT(ok == pdPASS);
}
