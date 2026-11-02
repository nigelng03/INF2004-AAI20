#include "scanner.h"
#include <stdlib.h>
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

static volatile uint32_t g_status;          /* obstacle_status_t, scanner task writes */
static volatile uint32_t g_rise_us;         /* ISR only */
static TaskHandle_t volatile g_waiter;      /* task waiting for the echo */
static SemaphoreHandle_t g_us_mutex;
static volatile bool g_scanning;
static int g_angle;                         /* servo angle, controller task only */
static uint8_t g_no_rise_count;

/* ---------------------------------------------------------------- echo ISR */
static void echo_isr(uint gpio, uint32_t events) {
    (void)gpio;
    uint32_t now = time_us_32();
    if (events & GPIO_IRQ_EDGE_RISE) {
        g_rise_us = now;
        return;
    }
    TaskHandle_t waiter = g_waiter;
    if (waiter) {
        uint32_t width = now - g_rise_us;
        if (width > 0xFFFF) width = 0xFFFF;              /* 16 bits: up to 65 ms */
        BaseType_t woken = pdFALSE;
        xTaskNotifyFromISR(waiter, width, eSetValueWithOverwrite, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* ---------------------------------------------------------------- servo */
static void servo_write(int deg) {
    g_angle = deg;
    if (SERVO_REVERSED) deg = -deg;
    if (deg > 90) deg = 90;
    if (deg < -90) deg = -90;
    uint32_t us = (uint32_t)(SERVO_MIN_US + (deg + 90) * (SERVO_MAX_US - SERVO_MIN_US) / 180);
    pwm_set_gpio_level(SERVO_GP, (uint16_t)us);        /* 1 MHz PWM tick: level = us */
}

void scanner_point(int deg) {
    if (deg > SERVO_LIMIT_DEG) deg = SERVO_LIMIT_DEG;
    if (deg < -SERVO_LIMIT_DEG) deg = -SERVO_LIMIT_DEG;
    while (abs(deg - g_angle) > SERVO_STEP_DEG) {      /* calm: small steps */
        servo_write(g_angle + (deg > g_angle ? SERVO_STEP_DEG : -SERVO_STEP_DEG));
        vTaskDelay(pdMS_TO_TICKS(SERVO_STEP_MS));
    }
    servo_write(deg);
}

void scanner_init(void) {
    gpio_init(TRIG_GP);
    gpio_set_dir(TRIG_GP, GPIO_OUT);
    gpio_put(TRIG_GP, 0);
    gpio_init(ECHO_GP);
    gpio_set_dir(ECHO_GP, GPIO_IN);
    gpio_irq_attach(ECHO_GP, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, echo_isr);

    gpio_set_function(SERVO_GP, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(SERVO_GP);
    pwm_set_clkdiv(slice, 125.0f);                      /* 125 MHz / 125 = 1 MHz */
    pwm_set_wrap(slice, 20000 - 1);                     /* 50 Hz */
    pwm_set_enabled(slice, true);
    servo_write(0);                                     /* one-off at start-up */

    g_us_mutex = xSemaphoreCreateMutex();
    configASSERT(g_us_mutex);
}

/* ---------------------------------------------------------------- ping */
uint16_t scanner_ping_cm(uint16_t max_cm) {
    uint16_t result = DISTANCE_NONE_CM;
    xSemaphoreTake(g_us_mutex, portMAX_DELAY);
    if (gpio_get(ECHO_GP)) {
        /* this sensor holds ECHO high ~200 ms after a ping that heard nothing */
        xSemaphoreGive(g_us_mutex);
        return DISTANCE_NONE_CM;
    }
    xTaskNotifyStateClear(NULL);
    g_waiter = xTaskGetCurrentTaskHandle();
    gpio_put(TRIG_GP, 1);
    busy_wait_us_32(10);
    gpio_put(TRIG_GP, 0);
    uint32_t width = 0;
    /* echo starts ~0.5 ms after the trigger; allow the round trip for max_cm */
    TickType_t wait = pdMS_TO_TICKS((uint32_t)max_cm * 58u / 1000u + 3u);
    bool got = xTaskNotifyWait(0, 0xFFFFFFFFu, &width, wait) == pdTRUE;
    g_waiter = NULL;
    if (got && width > 0) {
        uint32_t cm = width / 58u;
        if (cm <= max_cm) result = (uint16_t)cm;
        g_no_rise_count = 0;
    } else if (!gpio_get(ECHO_GP)) {
        if (g_no_rise_count < 255) g_no_rise_count++;   /* no echo pulse at all */
    } else {
        g_no_rise_count = 0;                             /* long pulse: sensor alive */
    }
    faults_assign(FAULT_NO_ECHO, g_no_rise_count >= 10);
    xSemaphoreGive(g_us_mutex);
    return result;
}

obstacle_status_t scanner_get_status(void) {
    obstacle_status_t s;
    s.raw = packed_read(&g_status);
    return s;
}

static void scanner_task(void *arg) {
    (void)arg;
    uint8_t near = 0, clear = 0, seq = 0;
    bool blocked = false;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PING_PERIOD_MS));
        if (g_scanning) {
            near = clear = 0;
            blocked = false;
            continue;
        }
        uint16_t d = scanner_ping_cm(OBSTACLE_TRIGGER_CM + 30);
        bool close;
        if (blocked) {        /* stay stopped while anything is near, however close */
            close = d != DISTANCE_NONE_CM && d < OBSTACLE_TRIGGER_CM + OBSTACLE_RESUME_MARGIN_CM;
        } else {              /* very close echoes while driving = the car seeing itself */
            close = d != DISTANCE_NONE_CM && d >= OBSTACLE_MIN_CM && d < OBSTACLE_TRIGGER_CM;
        }
        near = close ? (uint8_t)(near < 255 ? near + 1 : 255) : 0;
        clear = close ? 0 : (uint8_t)(clear < 255 ? clear + 1 : 255);
        if (!blocked && near >= OBSTACLE_CONFIRM) blocked = true;
        else if (blocked && clear >= 2) blocked = false;

        obstacle_status_t s = { .raw = 0 };
        s.f.distance_cm = d;
        s.f.blocked = blocked;
        s.f.seq = seq++;
        packed_publish(&g_status, s.raw);
    }
}

void scanner_start_task(void) {
    BaseType_t ok = xTaskCreate(scanner_task, "scanner", 1024, NULL, PRIO_SCANNER, NULL);
    configASSERT(ok == pdPASS);
}

/* ---------------------------------------------------------------- scan */
static uint16_t measure_at(int deg) {
    scanner_point(deg);
    vTaskDelay(pdMS_TO_TICKS(SERVO_SETTLE_MS));
    uint16_t r[3];
    uint8_t n = 0;
    for (int i = 0; i < 3; i++) {
        while (gpio_get(ECHO_GP)) vTaskDelay(pdMS_TO_TICKS(5));
        uint16_t d = scanner_ping_cm(SCAN_RANGE_CM);
        if (d != DISTANCE_NONE_CM && d >= OBSTACLE_MIN_CM) r[n++] = d;   /* skip self-echo */
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    if (n == 0) return DISTANCE_NONE_CM;
    for (uint8_t i = 1; i < n; i++)                     /* median of up to 3 */
        for (uint8_t j = i; j > 0 && r[j - 1] > r[j]; j--) {
            uint16_t t = r[j]; r[j] = r[j - 1]; r[j - 1] = t;
        }
    return r[n / 2];
}

obstacle_profile_t scanner_scan(int16_t *left_extent_cm, int16_t *right_extent_cm) {
    scan_point_t pts[32];
    uint8_t n = 0;
    g_scanning = true;
    for (int a = SCAN_START_DEG; a <= SCAN_STOP_DEG && n < 32; a += SCAN_STEP_DEG) {
        pts[n].angle_deg = (int8_t)a;
        pts[n].distance_cm = measure_at(a);
        n++;
    }
    scan_point_t tmp[32];
    for (uint8_t i = 0; i < n; i++) tmp[i] = pts[i];
    obstacle_profile_t coarse = obstacle_profile(tmp, n, SCAN_RANGE_CM, OBSTACLE_DEPTH_TOL_CM,
                                                 OBSTACLE_JUMP_CM, NULL, NULL);
    if (coarse.f.valid) {                               /* fine steps beyond each edge */
        int edges[2] = {(int)coarse.f.left_edge * 5 - 45, (int)coarse.f.right_edge * 5 - 45};
        int outward[2] = {1, -1};
        for (int e = 0; e < 2; e++) {
            for (int k = 1; k <= SCAN_STEP_DEG / SCAN_FINE_STEP_DEG && n < 32; k++) {
                int a = edges[e] + outward[e] * k * SCAN_FINE_STEP_DEG;
                if (a < SCAN_START_DEG || a > SCAN_STOP_DEG || a % SCAN_STEP_DEG == 0) continue;
                pts[n].angle_deg = (int8_t)a;
                pts[n].distance_cm = measure_at(a);
                n++;
            }
        }
    }
    scanner_point(0);
    g_scanning = false;
    return obstacle_profile(pts, n, SCAN_RANGE_CM, OBSTACLE_DEPTH_TOL_CM, OBSTACLE_JUMP_CM,
                            left_extent_cm, right_extent_cm);
}

/* ---------------------------------------------------------------- bypass */
static bool line_seen(void) {
    line_status_t s = line_get_status();
    return s.f.edge >= 7 || s.f.center >= 7;            /* LINE_SEEN 0.45 of 15 */
}

bool scanner_bypass(const obstacle_profile_t *p, int16_t left_extent_cm,
                    int16_t right_extent_cm, bool (*abort)(void)) {
    float side = p->f.side_left ? 1.0f : -1.0f;
    float edge_cm = p->f.side_left ? (float)left_extent_cm : -(float)right_extent_cm;
    float offset = (edge_cm > 0 ? edge_cm * 10.0f : 0.0f) + BYPASS_MARGIN_MM + CAR_HALF_WIDTH_MM;
    float past = (float)p->f.distance_cm * 10.0f + OBSTACLE_DEPTH_MM + BYPASS_MARGIN_MM;
    float v = BYPASS_SPEED_MM_S;
    if (!motion_turn(90.0f * side, v, abort)) return false;
    if (!motion_drive_distance(offset, v, abort)) return false;
    if (!motion_turn(-90.0f * side, v, abort)) return false;
    if (!motion_drive_distance(past, v, abort)) return false;
    if (!motion_turn(-90.0f * side, v, abort)) return false;
    if (!motion_drive_until(line_seen, v, offset + REACQUIRE_MAX_MM, abort)) return false;
    motion_drive_distance(SENSOR_TO_AXLE_MM, v, abort);
    return motion_turn(90.0f * side, v, abort);
}
