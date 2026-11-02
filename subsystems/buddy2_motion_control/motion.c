#include "motion.h"
#include <math.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "config.h"
#include "faults.h"
#include "gpio_irq.h"
#include "platform.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

/* ---------------------------------------------------------------- shared data */
static volatile int32_t g_count[2];        /* ISR writes, tasks read (atomic loads) */
static volatile uint32_t g_status;         /* motion_status_t, motion task writes */
static QueueHandle_t g_cmd_queue;          /* length 1, motion_cmd_t.raw */

/* Calibration: written rarely by the controller, read by the motion task.
 * Two floats can't be stored atomically, so both sides copy them inside a
 * critical section. */
static float g_mm_per_count = DEFAULT_MM_PER_COUNT;
static float g_track_width_mm = DEFAULT_TRACK_WIDTH_MM;
static bool g_calibrated;

static uint g_pwm_wrap;

/* ---------------------------------------------------------------- hardware */
static void pwm_pin_init(uint gpio) {
    gpio_set_function(gpio, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(gpio);
    uint32_t clk = clock_get_hz(clk_sys);
    g_pwm_wrap = clk / MOTOR_PWM_FREQ_HZ - 1;  /* 125 MHz / 2 kHz = 62499 */
    if (g_pwm_wrap > 65535) g_pwm_wrap = 65535;
    pwm_set_wrap(slice, (uint16_t)g_pwm_wrap);
    pwm_set_gpio_level(gpio, 0);
    pwm_set_enabled(slice, true);
}

static void motor_set(int wheel, float duty) {
    static const uint8_t pin_a[2] = {LEFT_MOTOR_A_GP, RIGHT_MOTOR_A_GP};
    static const uint8_t pin_b[2] = {LEFT_MOTOR_B_GP, RIGHT_MOTOR_B_GP};
    static const bool reversed[2] = {LEFT_MOTOR_REVERSED, RIGHT_MOTOR_REVERSED};
    if (duty > 1.0f) duty = 1.0f;
    if (duty < -1.0f) duty = -1.0f;
    if (reversed[wheel]) duty = -duty;
    uint16_t level = (uint16_t)(fabsf(duty) * (float)g_pwm_wrap);
    if (duty >= 0.0f) {
        pwm_set_gpio_level(pin_b[wheel], 0);
        pwm_set_gpio_level(pin_a[wheel], level);
    } else {
        pwm_set_gpio_level(pin_a[wheel], 0);
        pwm_set_gpio_level(pin_b[wheel], level);
    }
}

static void encoder_isr(uint gpio, uint32_t events) {
    (void)events;
    if (gpio == LEFT_ENC_A_GP) {
        int step = gpio_get(LEFT_ENC_B_GP) ? -1 : 1;
        g_count[0] += LEFT_ENCODER_REVERSED ? -step : step;   /* only writer: ISR */
    } else {
        int step = gpio_get(RIGHT_ENC_B_GP) ? -1 : 1;
        g_count[1] += RIGHT_ENCODER_REVERSED ? -step : step;
    }
}

void motion_init(void) {
    pwm_pin_init(LEFT_MOTOR_A_GP);
    pwm_pin_init(LEFT_MOTOR_B_GP);
    pwm_pin_init(RIGHT_MOTOR_A_GP);
    pwm_pin_init(RIGHT_MOTOR_B_GP);
    const uint enc[4] = {LEFT_ENC_A_GP, LEFT_ENC_B_GP, RIGHT_ENC_A_GP, RIGHT_ENC_B_GP};
    for (int i = 0; i < 4; i++) {
        gpio_init(enc[i]);
        gpio_set_dir(enc[i], GPIO_IN);
    }
    gpio_irq_attach(LEFT_ENC_A_GP, GPIO_IRQ_EDGE_RISE, encoder_isr);
    gpio_irq_attach(RIGHT_ENC_A_GP, GPIO_IRQ_EDGE_RISE, encoder_isr);
    g_cmd_queue = xQueueCreate(1, sizeof(uint32_t));
    configASSERT(g_cmd_queue);
}

/* ---------------------------------------------------------------- API */
void motion_command(motion_mode_t mode, int16_t left, int16_t right) {
    motion_cmd_t c = { .raw = 0 };
    c.f.mode = mode;
    c.f.left = clamp_i32(left, -1023, 1023);
    c.f.right = clamp_i32(right, -1023, 1023);
    uint32_t raw = c.raw;
    xQueueOverwrite(g_cmd_queue, &raw);
}

void motion_stop(void) {
    motion_command(MOTION_STOP, 0, 0);
}

void motion_emergency_stop(void) {
    pwm_set_gpio_level(LEFT_MOTOR_A_GP, 0);
    pwm_set_gpio_level(LEFT_MOTOR_B_GP, 0);
    pwm_set_gpio_level(RIGHT_MOTOR_A_GP, 0);
    pwm_set_gpio_level(RIGHT_MOTOR_B_GP, 0);
}

motion_status_t motion_get_status(void) {
    motion_status_t s;
    s.raw = packed_read(&g_status);
    return s;
}

void motion_get_counts(int32_t *left, int32_t *right) {
    *left = g_count[0];                    /* aligned 32-bit loads: atomic */
    *right = g_count[1];
}

void motion_set_calibration(float mm_per_count, float track_width_mm, bool calibrated) {
    critical_state_t s = critical_enter();
    g_mm_per_count = mm_per_count;
    g_track_width_mm = track_width_mm;
    g_calibrated = calibrated;
    critical_exit(s);
}

void motion_get_calibration(float *mm_per_count, float *track_width_mm) {
    critical_state_t s = critical_enter();
    *mm_per_count = g_mm_per_count;
    *track_width_mm = g_track_width_mm;
    critical_exit(s);
}

bool motion_is_calibrated(void) {
    return g_calibrated;
}

float motion_distance_mm(void) {
    int32_t l, r;
    float mpc, tw;
    motion_get_counts(&l, &r);
    motion_get_calibration(&mpc, &tw);
    return ((float)l + (float)r) * 0.5f * mpc;
}

/* ---------------------------------------------------------------- PID task */
typedef struct {
    float target;          /* counts/s */
    float measured;        /* counts/s, smoothed */
    float integral;
    float duty;
    int32_t last_count;
    uint16_t stall_ms;
} wheel_t;

static void wheel_update(wheel_t *w, int index, int32_t count, uint32_t dt_ms, bool open_loop) {
    float rate = (float)(count - w->last_count) * 1000.0f / (float)dt_ms;
    w->last_count = count;
    w->measured = 0.6f * w->measured + 0.4f * rate;

    if (fabsf(w->duty) > 0.4f && fabsf(rate) < 1.0f) {
        w->stall_ms = (uint16_t)((w->stall_ms + dt_ms) > 60000 ? 60000 : w->stall_ms + dt_ms);
    } else {
        w->stall_ms = 0;
    }
    if (!open_loop) {
        if (w->target == 0.0f) {
            w->integral = 0.0f;
            w->duty = 0.0f;
        } else {
            float error = w->target - w->measured;
            w->integral += error * (float)dt_ms / 1000.0f;
            float limit = SPEED_I_LIMIT / SPEED_KI;
            if (w->integral > limit) w->integral = limit;
            if (w->integral < -limit) w->integral = -limit;
            w->duty = w->target / MAX_COUNTS_PER_S + SPEED_KP * error + SPEED_KI * w->integral;
        }
    }
    motor_set(index, w->duty);
}

static void motion_task(void *arg) {
    (void)arg;
    wheel_t wheel[2] = {0};
    motion_cmd_t cmd = { .raw = 0 };
    int32_t l, r;
    motion_get_counts(&l, &r);
    wheel[0].last_count = l;
    wheel[1].last_count = r;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SPEED_PERIOD_MS));
        uint32_t raw;
        if (xQueueReceive(g_cmd_queue, &raw, 0) == pdTRUE) {
            motion_cmd_t next = { .raw = raw };
            if (next.f.mode != cmd.f.mode) {
                wheel[0].integral = wheel[1].integral = 0.0f;
            }
            cmd = next;
        }
        float mpc, tw;
        motion_get_calibration(&mpc, &tw);
        bool open_loop = cmd.f.mode == MOTION_DUTY;
        if (cmd.f.mode == MOTION_SPEED) {
            wheel[0].target = (float)cmd.f.left / mpc;
            wheel[1].target = (float)cmd.f.right / mpc;
        } else if (cmd.f.mode == MOTION_DUTY) {
            wheel[0].duty = (float)cmd.f.left / 100.0f;
            wheel[1].duty = (float)cmd.f.right / 100.0f;
        } else {
            wheel[0].target = wheel[1].target = 0.0f;
        }
        motion_get_counts(&l, &r);
        wheel_update(&wheel[0], 0, l, SPEED_PERIOD_MS, open_loop);
        wheel_update(&wheel[1], 1, r, SPEED_PERIOD_MS, open_loop);

        motion_status_t s = { .raw = 0 };
        s.f.left_mm_s = clamp_i32((int32_t)(wheel[0].measured * mpc), -1023, 1023);
        s.f.right_mm_s = clamp_i32((int32_t)(wheel[1].measured * mpc), -1023, 1023);
        s.f.left_stall = wheel[0].stall_ms >= STALL_MS;
        s.f.right_stall = wheel[1].stall_ms >= STALL_MS;
        s.f.calibrated = motion_is_calibrated();
        packed_publish(&g_status, s.raw);
        faults_assign(FAULT_MOTOR_STALL, s.f.left_stall || s.f.right_stall);
    }
}

void motion_start_task(void) {
    BaseType_t ok = xTaskCreate(motion_task, "motion", 1024, NULL, PRIO_MOTION, NULL);
    configASSERT(ok == pdPASS);
}

/* ---------------------------------------------------------------- blocking moves */
static bool run_until(bool (*done)(void *), void *ctx, motion_abort_fn abort, uint32_t timeout_ms) {
    TickType_t start = xTaskGetTickCount();
    vTaskDelay(pdMS_TO_TICKS(2 * SPEED_PERIOD_MS));   /* let the PID start before stall checks */
    while (!done(ctx)) {
        motion_status_t s = motion_get_status();
        if ((abort && abort()) || s.f.left_stall || s.f.right_stall ||
            (xTaskGetTickCount() - start) > pdMS_TO_TICKS(timeout_ms)) {
            motion_stop();
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    motion_stop();
    return true;
}

static uint32_t timeout_for(float mm, float speed) {
    return (uint32_t)(fabsf(mm) / fmaxf(fabsf(speed), 1.0f) * 2000.0f) + 1500u;
}

typedef struct { float start, target; } dist_ctx_t;
static bool dist_done(void *p) {
    dist_ctx_t *c = p;
    return fabsf(motion_distance_mm() - c->start) >= c->target;
}

bool motion_drive_distance(float mm, float speed_mm_s, motion_abort_fn abort) {
    dist_ctx_t c = { motion_distance_mm(), fabsf(mm) };
    int16_t v = (int16_t)(mm >= 0 ? fabsf(speed_mm_s) : -fabsf(speed_mm_s));
    motion_command(MOTION_SPEED, v, v);
    return run_until(dist_done, &c, abort, timeout_for(mm, speed_mm_s));
}

typedef struct { int32_t l0, r0; float arc_counts; } turn_ctx_t;
static bool turn_done(void *p) {
    turn_ctx_t *c = p;
    int32_t l, r;
    motion_get_counts(&l, &r);
    float moved = (fabsf((float)(l - c->l0)) + fabsf((float)(r - c->r0))) * 0.5f;
    return moved >= c->arc_counts;
}

bool motion_turn(float deg, float speed_mm_s, motion_abort_fn abort) {
    float mpc, tw;
    motion_get_calibration(&mpc, &tw);
    turn_ctx_t c;
    motion_get_counts(&c.l0, &c.r0);
    c.arc_counts = 3.14159265f * tw * fabsf(deg) / 360.0f / mpc;
    int16_t v = (int16_t)fabsf(speed_mm_s);
    if (deg >= 0) {
        motion_command(MOTION_SPEED, (int16_t)-v, v);     /* left turn: left wheel back */
    } else {
        motion_command(MOTION_SPEED, v, (int16_t)-v);
    }
    return run_until(turn_done, &c, abort, timeout_for(c.arc_counts * mpc, speed_mm_s));
}

typedef struct { bool (*cond)(void); float start, max_mm; bool found; } until_ctx_t;
static bool until_done(void *p) {
    until_ctx_t *c = p;
    if (c->cond()) {
        c->found = true;
        return true;
    }
    return fabsf(motion_distance_mm() - c->start) >= c->max_mm;
}

bool motion_drive_until(bool (*cond)(void), float speed_mm_s, float max_mm, motion_abort_fn abort) {
    until_ctx_t c = { cond, motion_distance_mm(), max_mm, false };
    motion_command(MOTION_SPEED, (int16_t)speed_mm_s, (int16_t)speed_mm_s);
    run_until(until_done, &c, abort, timeout_for(max_mm, speed_mm_s));
    return c.found;
}
