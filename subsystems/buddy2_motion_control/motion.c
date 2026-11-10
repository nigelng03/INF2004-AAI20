/** @file motion.c
 *
 * @brief Buddy 2: motor PWM, encoder ISR, PID speed task and blocking moves.
 */

#include <math.h>
#include "motion.h"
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

#define WHEEL_LEFT          0u
#define WHEEL_RIGHT         1u
#define WHEEL_COUNT         2u
#define ENCODER_PIN_COUNT   4u
#define PWM_MAX_WRAP        65535u
#define DUTY_MAX            1.0f
#define PERCENT_PER_UNIT    100.0f
#define MS_PER_S            1000.0f
#define RATE_KEEP           0.6f     /* Speed smoothing: old value weight.  */
#define RATE_NEW            0.4f     /* Speed smoothing: new sample weight. */
#define STALL_DUTY          0.4f     /* Driven harder than this ...        */
#define STALL_RATE          1.0f     /* ... but slower than this = stalled. */
#define STALL_MS_CAP        60000u
#define MOVE_POLL_MS        5u
#define MOVE_START_PERIODS  2u       /* Let the PID start before checks.   */
#define TIMEOUT_MS_PER_RATE 2000.0f  /* Twice the ideal travel time.       */
#define TIMEOUT_MARGIN_MS   1500u
#define MIN_SPEED_MM_S      1.0f
#define PI_F                3.14159265f
#define DEGREES_PER_TURN    360.0f
#define HALF                0.5f
#define MOTION_STACK_WORDS  1024u
#define MOTION_QUEUE_LENGTH 1u

/* PID state of one wheel (private to the motion task). */
typedef struct
{
    int32_t   command;      /* Commanded mm/s (SPEED) or % (DUTY).  */
    float32_t target;       /* counts/s.                            */
    float32_t measured;     /* counts/s, smoothed.                  */
    float32_t integral;
    float32_t duty;         /* -1..+1.                              */
    int32_t   last_count;
    uint16_t  stall_ms;
} motion_wheel_t;

/* Context of a "drive a distance" move. */
typedef struct
{
    float32_t start_mm;
    float32_t target_mm;
} motion_distance_ctx_t;

/* Context of a spin-on-the-spot move. */
typedef struct
{
    int32_t   left_start;
    int32_t   right_start;
    float32_t arc_counts;
} motion_turn_ctx_t;

/* Context of a "turn until a condition" move. */
typedef struct
{
    motion_turn_ctx_t     turn;
    float32_t             min_counts;   /* Ignore the condition before.  */
    motion_condition_fn_t p_condition;
    bool                  b_found;
} motion_turn_until_ctx_t;

/* Context of a "drive until a condition" move. */
typedef struct
{
    motion_condition_fn_t p_condition;
    float32_t             start_mm;
    float32_t             max_mm;
    bool                  b_found;
} motion_until_ctx_t;

/* Returns true when a blocking move has reached its goal. */
typedef bool (*motion_done_fn_t)(void * p_ctx);

/* ------------------------------------------------------------ shared data */
static volatile int32_t  g_counts[WHEEL_COUNT];  /* ISR writes, tasks read. */
static volatile uint32_t g_status;               /* packed_motion_status_t. */
static QueueHandle_t     gh_cmd_queue;           /* packed_motion_cmd_t.    */

/* Calibration: written rarely by the controller, read by the motion task.
 * Two floats can't be stored atomically, so both sides copy them inside a
 * critical section.
 */
static float32_t         g_mm_per_count   = DEFAULT_MM_PER_COUNT;
static float32_t         g_track_width_mm = DEFAULT_TRACK_WIDTH_MM;
static volatile bool     gb_calibrated;
static uint32_t          g_pwm_wrap;

static void     motion_pwm_pin_init(uint gpio);
static void     motion_motor_set(uint32_t wheel, float32_t duty);
static void     motion_encoder_isr(uint gpio, uint32_t events);
static void     motion_wheel_update(motion_wheel_t * p_wheel, uint32_t wheel,
                                    int32_t count, bool b_open_loop);
static void     motion_task(void * p_arg);
static bool     motion_run_until(motion_done_fn_t p_done, void * p_ctx,
                                 motion_abort_fn_t p_abort,
                                 uint32_t timeout_ms);
static uint32_t motion_timeout_ms(float32_t distance_mm,
                                  float32_t speed_mm_s);
static bool     motion_distance_done(void * p_ctx);
static bool     motion_turn_done(void * p_ctx);
static bool     motion_until_done(void * p_ctx);
static bool     motion_turn_until_done(void * p_ctx);
static float32_t motion_turned_counts(motion_turn_ctx_t const * p_move);
static int16_t  motion_speed_to_i16(float32_t speed_mm_s);

/*!
 * @brief Set up the motor PWM, encoder pins and ISR, and the command queue.
 */
void
motion_init (void)
{
    uint const encoder_pins[ENCODER_PIN_COUNT] =
    {
        LEFT_ENC_A_GP, LEFT_ENC_B_GP, RIGHT_ENC_A_GP, RIGHT_ENC_B_GP
    };

    motion_pwm_pin_init(LEFT_MOTOR_A_GP);
    motion_pwm_pin_init(LEFT_MOTOR_B_GP);
    motion_pwm_pin_init(RIGHT_MOTOR_A_GP);
    motion_pwm_pin_init(RIGHT_MOTOR_B_GP);

    for (uint32_t index = 0u; index < ENCODER_PIN_COUNT; index++)
    {
        gpio_init(encoder_pins[index]);
        gpio_set_dir(encoder_pins[index], GPIO_IN);
    }

    gpio_irq_attach(LEFT_ENC_A_GP, GPIO_IRQ_EDGE_RISE, motion_encoder_isr);
    gpio_irq_attach(RIGHT_ENC_A_GP, GPIO_IRQ_EDGE_RISE, motion_encoder_isr);
    gh_cmd_queue = xQueueCreate(MOTION_QUEUE_LENGTH, sizeof(uint32_t));
    configASSERT(NULL != gh_cmd_queue);
}

/*!
 * @brief Start the PID task.
 */
void
motion_start_task (void)
{
    BaseType_t result = xTaskCreate(motion_task, "motion", MOTION_STACK_WORDS,
                                    NULL, PRIO_MOTION, NULL);

    configASSERT(pdPASS == result);
}

/*!
 * @brief Send a new command to the motion task (the newest one wins).
 *
 * @param[in] mode   MOTION_STOP, MOTION_SPEED or MOTION_DUTY.
 * @param[in] left   Left wheel: mm/s (SPEED) or percent (DUTY).
 * @param[in] right  Right wheel: mm/s (SPEED) or percent (DUTY).
 */
void
motion_command (packed_motion_mode_t mode, int16_t left, int16_t right)
{
    packed_motion_cmd_t cmd = { .raw = 0u };
    uint32_t            raw;

    cmd.f.mode  = mode;
    cmd.f.left  = packed_to_field(packed_clamp_i32(left, -SPEED_FIELD_MAX,
                                                   SPEED_FIELD_MAX),
                                  SPEED_FIELD_BITS);
    cmd.f.right = packed_to_field(packed_clamp_i32(right, -SPEED_FIELD_MAX,
                                                   SPEED_FIELD_MAX),
                                  SPEED_FIELD_BITS);
    raw = cmd.raw;
    (void) xQueueOverwrite(gh_cmd_queue, &raw);
}

/*!
 * @brief Ask the motion task to stop both wheels.
 */
void
motion_stop (void)
{
    motion_command(MOTION_STOP, 0, 0);
}

/*!
 * @brief Switch the motor PWM off directly (for fault hooks and asserts).
 */
void
motion_emergency_stop (void)
{
    pwm_set_gpio_level(LEFT_MOTOR_A_GP, 0u);
    pwm_set_gpio_level(LEFT_MOTOR_B_GP, 0u);
    pwm_set_gpio_level(RIGHT_MOTOR_A_GP, 0u);
    pwm_set_gpio_level(RIGHT_MOTOR_B_GP, 0u);
}

/*!
 * @brief The latest published motion status.
 *
 * @return The packed status (speeds are two's complement fields).
 */
packed_motion_status_t
motion_get_status (void)
{
    packed_motion_status_t status;

    status.raw = packed_read(&g_status);

    return (status);
}

/*!
 * @brief Read both encoder counts (each an atomic aligned 32-bit load).
 *
 * @param[out] p_left   Left wheel count.
 * @param[out] p_right  Right wheel count.
 */
void
motion_get_counts (int32_t * p_left, int32_t * p_right)
{
    *p_left  = g_counts[WHEEL_LEFT];
    *p_right = g_counts[WHEEL_RIGHT];
}

/*!
 * @brief Calibrate both values together (copied under a critical section).
 *
 * @param[in] mm_per_count    Distance per encoder count.
 * @param[in] track_width_mm  Distance between the wheels.
 * @param[in] b_calibrated    true once the spin step has passed.
 */
void
motion_set_calibration (float32_t mm_per_count, float32_t track_width_mm,
                        bool b_calibrated)
{
    platform_critical_t saved = platform_critical_enter();

    g_mm_per_count   = mm_per_count;
    g_track_width_mm = track_width_mm;
    gb_calibrated    = b_calibrated;
    platform_critical_exit(saved);
}

/*!
 * @brief Read both calibration values together.
 *
 * @param[out] p_mm_per_count    Distance per encoder count.
 * @param[out] p_track_width_mm  Distance between the wheels.
 */
void
motion_get_calibration (float32_t * p_mm_per_count,
                        float32_t * p_track_width_mm)
{
    platform_critical_t saved = platform_critical_enter();

    *p_mm_per_count   = g_mm_per_count;
    *p_track_width_mm = g_track_width_mm;
    platform_critical_exit(saved);
}

/*!
 * @brief Has the motion self-calibration (spin step) passed?
 *
 * @return true if calibrated.
 */
bool
motion_is_calibrated (void)
{
    return (gb_calibrated);
}

/*!
 * @brief Distance driven since boot: the average of both wheels.
 *
 * @return Millimetres (signed: negative after reversing).
 */
float32_t
motion_distance_mm (void)
{
    int32_t   left;
    int32_t   right;
    float32_t mm_per_count;
    float32_t track_width_mm;
    float32_t sum;

    motion_get_counts(&left, &right);
    motion_get_calibration(&mm_per_count, &track_width_mm);
    sum = ((float32_t) left) + ((float32_t) right);  /* Cast: count to float. */

    return (sum * HALF * mm_per_count);
}

/*!
 * @brief Drive straight for a distance (blocks the calling task).
 *
 * @param[in] distance_mm  Distance; negative = backwards.
 * @param[in] speed_mm_s   Speed magnitude.
 * @param[in] p_abort      Checked while driving; may be NULL.
 *
 * @return false if aborted, timed out or a wheel stalled.
 */
bool
motion_drive_distance (float32_t distance_mm, float32_t speed_mm_s,
                       motion_abort_fn_t p_abort)
{
    motion_distance_ctx_t ctx;
    float32_t             speed = fabsf(speed_mm_s);
    int16_t               wheel_speed;

    ctx.start_mm  = motion_distance_mm();
    ctx.target_mm = fabsf(distance_mm);

    if (distance_mm < 0.0f)
    {
        speed = -speed;
    }

    wheel_speed = motion_speed_to_i16(speed);
    motion_command(MOTION_SPEED, wheel_speed, wheel_speed);

    return (motion_run_until(motion_distance_done, &ctx, p_abort,
                             motion_timeout_ms(distance_mm, speed_mm_s)));
}

/*!
 * @brief Spin on the spot by an angle (blocks the calling task).
 *
 * @param[in] degrees     Angle; positive = left.
 * @param[in] speed_mm_s  Wheel speed magnitude.
 * @param[in] p_abort     Checked while turning; may be NULL.
 *
 * @return false if aborted, timed out or a wheel stalled.
 */
bool
motion_turn (float32_t degrees, float32_t speed_mm_s,
             motion_abort_fn_t p_abort)
{
    motion_turn_ctx_t ctx;
    float32_t         mm_per_count;
    float32_t         track_width_mm;
    int16_t           wheel_speed = motion_speed_to_i16(fabsf(speed_mm_s));

    motion_get_calibration(&mm_per_count, &track_width_mm);
    motion_get_counts(&ctx.left_start, &ctx.right_start);
    ctx.arc_counts = ((PI_F * track_width_mm * fabsf(degrees))
                      / DEGREES_PER_TURN) / mm_per_count;

    if (degrees >= 0.0f)
    {
        /* Left turn: left wheel backwards. Cast: |speed| <= 32767. */
        motion_command(MOTION_SPEED, (int16_t) -wheel_speed, wheel_speed);
    }
    else
    {
        /* Cast: |speed| <= 32767, so the negation fits int16_t. */
        motion_command(MOTION_SPEED, wheel_speed, (int16_t) -wheel_speed);
    }

    return (motion_run_until(motion_turn_done, &ctx, p_abort,
                             motion_timeout_ms(ctx.arc_counts * mm_per_count,
                                               speed_mm_s)));
}

/*!
 * @brief Spin on the spot until a condition is true (checked only after
 * min_degrees) or max_degrees is reached. Used to turn back onto the line
 * after an obstacle bypass: stop where the line is instead of a fixed 90.
 *
 * @param[in] max_degrees  + = left (counter-clockwise), - = right.
 * @param[in] min_degrees  Turn at least this far (same sign ignored).
 * @param[in] speed_mm_s   Wheel speed (magnitude used).
 * @param[in] p_condition  Checked while turning.
 * @param[in] p_abort      Checked while turning; may be NULL.
 *
 * @return true only if the condition became true.
 */
bool
motion_turn_until (float32_t max_degrees, float32_t min_degrees,
                   float32_t speed_mm_s, motion_condition_fn_t p_condition,
                   motion_abort_fn_t p_abort)
{
    motion_turn_until_ctx_t ctx;
    float32_t               mm_per_count;
    float32_t               track_width_mm;
    float32_t               counts_per_deg;
    int16_t                 wheel_speed = motion_speed_to_i16(
        fabsf(speed_mm_s));

    motion_get_calibration(&mm_per_count, &track_width_mm);
    motion_get_counts(&ctx.turn.left_start, &ctx.turn.right_start);
    counts_per_deg      = ((PI_F * track_width_mm) / DEGREES_PER_TURN)
                          / mm_per_count;
    ctx.turn.arc_counts = counts_per_deg * fabsf(max_degrees);
    ctx.min_counts      = counts_per_deg * fabsf(min_degrees);
    ctx.p_condition     = p_condition;
    ctx.b_found         = false;

    if (max_degrees >= 0.0f)
    {
        /* Left turn: left wheel backwards. Cast: |speed| <= 32767. */
        motion_command(MOTION_SPEED, (int16_t) -wheel_speed, wheel_speed);
    }
    else
    {
        /* Cast: |speed| <= 32767, so the negation fits int16_t. */
        motion_command(MOTION_SPEED, wheel_speed, (int16_t) -wheel_speed);
    }

    (void) motion_run_until(motion_turn_until_done, &ctx, p_abort,
                            motion_timeout_ms(ctx.turn.arc_counts
                                              * mm_per_count, speed_mm_s));

    return (ctx.b_found);
}

/*!
 * @brief Drive straight until a condition is true or max_mm is reached.
 *
 * @param[in] p_condition  Checked while driving.
 * @param[in] speed_mm_s   Speed; negative = backwards.
 * @param[in] max_mm       Give up after this distance.
 * @param[in] p_abort      Checked while driving; may be NULL.
 *
 * @return true only if the condition became true.
 */
bool
motion_drive_until (motion_condition_fn_t p_condition, float32_t speed_mm_s,
                    float32_t max_mm, motion_abort_fn_t p_abort)
{
    motion_until_ctx_t ctx;
    int16_t            wheel_speed = motion_speed_to_i16(speed_mm_s);

    ctx.p_condition = p_condition;
    ctx.start_mm    = motion_distance_mm();
    ctx.max_mm      = max_mm;
    ctx.b_found     = false;
    motion_command(MOTION_SPEED, wheel_speed, wheel_speed);
    (void) motion_run_until(motion_until_done, &ctx, p_abort,
                            motion_timeout_ms(max_mm, speed_mm_s));

    return (ctx.b_found);
}

/*!
 * @brief Configure one motor pin as a 2 kHz PWM output, level 0.
 *
 * @param[in] gpio  The motor driver input pin.
 */
static void
motion_pwm_pin_init (uint gpio)
{
    uint     slice = pwm_gpio_to_slice_num(gpio);
    uint32_t clock = clock_get_hz(clk_sys);

    gpio_set_function(gpio, GPIO_FUNC_PWM);
    g_pwm_wrap = (clock / MOTOR_PWM_FREQ_HZ) - 1u;  /* 125 MHz / 2 kHz. */

    if (g_pwm_wrap > PWM_MAX_WRAP)
    {
        g_pwm_wrap = PWM_MAX_WRAP;
    }

    /* Cast: g_pwm_wrap was limited to 65535 above. */
    pwm_set_wrap(slice, (uint16_t) g_pwm_wrap);
    pwm_set_gpio_level(gpio, 0u);
    pwm_set_enabled(slice, true);
}

/*!
 * @brief Drive one motor at a signed duty (-1..+1).
 *
 * @param[in] wheel  WHEEL_LEFT or WHEEL_RIGHT.
 * @param[in] duty   Signed duty; clamped to -1..+1.
 */
static void
motion_motor_set (uint32_t wheel, float32_t duty)
{
    static uint8_t const pin_a[WHEEL_COUNT] =
    {
        LEFT_MOTOR_A_GP, RIGHT_MOTOR_A_GP
    };
    static uint8_t const pin_b[WHEEL_COUNT] =
    {
        LEFT_MOTOR_B_GP, RIGHT_MOTOR_B_GP
    };
    static bool const    b_reversed[WHEEL_COUNT] =
    {
        (0 != LEFT_MOTOR_REVERSED), (0 != RIGHT_MOTOR_REVERSED)
    };
    float32_t            value = duty;
    uint16_t             level;

    if (value > DUTY_MAX)
    {
        value = DUTY_MAX;
    }

    if (value < -DUTY_MAX)
    {
        value = -DUTY_MAX;
    }

    if (b_reversed[wheel])
    {
        value = -value;
    }

    /* Cast: |value| <= 1 and g_pwm_wrap <= 65535, so the level fits. */
    level = (uint16_t) (fabsf(value) * ((float32_t) g_pwm_wrap));

    if (value >= 0.0f)
    {
        pwm_set_gpio_level(pin_b[wheel], 0u);
        pwm_set_gpio_level(pin_a[wheel], level);
    }
    else
    {
        pwm_set_gpio_level(pin_a[wheel], 0u);
        pwm_set_gpio_level(pin_b[wheel], level);
    }
}

/*!
 * @brief Encoder channel A rising edge: count +-1 from channel B's level.
 *
 * @param[in] gpio    The channel A pin that interrupted.
 * @param[in] events  Unused (rising edges only).
 */
static void
motion_encoder_isr (uint gpio, uint32_t events)
{
    int32_t step;

    (void) events;

    if (LEFT_ENC_A_GP == gpio)
    {
        step = gpio_get(LEFT_ENC_B_GP) ? -1 : 1;

        if (0 != LEFT_ENCODER_REVERSED)
        {
            step = -step;
        }

        g_counts[WHEEL_LEFT] += step;    /* Only writer: this ISR. */
    }
    else
    {
        step = gpio_get(RIGHT_ENC_B_GP) ? -1 : 1;

        if (0 != RIGHT_ENCODER_REVERSED)
        {
            step = -step;
        }

        g_counts[WHEEL_RIGHT] += step;
    }
}

/*!
 * @brief One PID step for one wheel, then drive its motor.
 *
 * @param[in,out] p_wheel      The wheel's PID state.
 * @param[in]     wheel        WHEEL_LEFT or WHEEL_RIGHT.
 * @param[in]     count        The wheel's encoder count now.
 * @param[in]     b_open_loop  true in MOTION_DUTY mode (duty is fixed).
 */
static void
motion_wheel_update (motion_wheel_t * p_wheel, uint32_t wheel, int32_t count,
                     bool b_open_loop)
{
    float32_t const dt_ms = SPEED_PERIOD_MS;
    float32_t       delta = count - p_wheel->last_count;
    float32_t       rate  = (delta * MS_PER_S) / dt_ms;

    p_wheel->last_count = count;
    p_wheel->measured   = (RATE_KEEP * p_wheel->measured) + (RATE_NEW * rate);

    if ((fabsf(p_wheel->duty) > STALL_DUTY) && (fabsf(rate) < STALL_RATE))
    {
        uint32_t stalled = p_wheel->stall_ms + SPEED_PERIOD_MS;

        /* Cast: stalled is capped at 60000, which fits uint16_t. */
        p_wheel->stall_ms = (uint16_t) ((stalled > STALL_MS_CAP)
                                        ? STALL_MS_CAP : stalled);
    }
    else
    {
        p_wheel->stall_ms = 0u;
    }

    if (!b_open_loop)
    {
        if (0 == p_wheel->command)
        {
            p_wheel->integral = 0.0f;
            p_wheel->duty     = 0.0f;
        }
        else
        {
            float32_t error = p_wheel->target - p_wheel->measured;
            float32_t limit = SPEED_I_LIMIT / SPEED_KI;

            p_wheel->integral += (error * dt_ms) / MS_PER_S;
            p_wheel->integral  = fmaxf(fminf(p_wheel->integral, limit),
                                       -limit);
            p_wheel->duty = (p_wheel->target / MAX_COUNTS_PER_S)
                            + (SPEED_KP * error)
                            + (SPEED_KI * p_wheel->integral);
        }
    }

    motion_motor_set(wheel, p_wheel->duty);
}

/*!
 * @brief The PID task: applies commands and publishes the motion status.
 *
 * @param[in] p_arg  Unused.
 */
static void
motion_task (void * p_arg)
{
    motion_wheel_t      wheels[WHEEL_COUNT] = {0};
    packed_motion_cmd_t cmd                 = { .raw = 0u };
    int32_t             left;
    int32_t             right;
    TickType_t          last_wake;

    (void) p_arg;
    motion_get_counts(&left, &right);
    wheels[WHEEL_LEFT].last_count  = left;
    wheels[WHEEL_RIGHT].last_count = right;
    last_wake = xTaskGetTickCount();

    for (;;)
    {
        uint32_t               raw;
        float32_t              mm_per_count;
        float32_t              track_width_mm;
        bool                   b_open_loop;
        packed_motion_status_t status = { .raw = 0u };

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SPEED_PERIOD_MS));

        if (pdTRUE == xQueueReceive(gh_cmd_queue, &raw, 0u))
        {
            packed_motion_cmd_t next = { .raw = raw };

            if (next.f.mode != cmd.f.mode)
            {
                wheels[WHEEL_LEFT].integral  = 0.0f;
                wheels[WHEEL_RIGHT].integral = 0.0f;
            }

            cmd = next;
        }

        motion_get_calibration(&mm_per_count, &track_width_mm);
        b_open_loop = (MOTION_DUTY == cmd.f.mode);
        wheels[WHEEL_LEFT].command  =
            packed_sign_extend(cmd.f.left, SPEED_FIELD_BITS);
        wheels[WHEEL_RIGHT].command =
            packed_sign_extend(cmd.f.right, SPEED_FIELD_BITS);

        if (MOTION_SPEED == cmd.f.mode)
        {
            wheels[WHEEL_LEFT].target  =
                wheels[WHEEL_LEFT].command / mm_per_count;
            wheels[WHEEL_RIGHT].target =
                wheels[WHEEL_RIGHT].command / mm_per_count;
        }
        else if (MOTION_DUTY == cmd.f.mode)
        {
            wheels[WHEEL_LEFT].duty  =
                wheels[WHEEL_LEFT].command / PERCENT_PER_UNIT;
            wheels[WHEEL_RIGHT].duty =
                wheels[WHEEL_RIGHT].command / PERCENT_PER_UNIT;
        }
        else
        {
            wheels[WHEEL_LEFT].command  = 0;
            wheels[WHEEL_RIGHT].command = 0;
            wheels[WHEEL_LEFT].target   = 0.0f;
            wheels[WHEEL_RIGHT].target  = 0.0f;
        }

        motion_get_counts(&left, &right);
        motion_wheel_update(&wheels[WHEEL_LEFT], WHEEL_LEFT, left,
                            b_open_loop);
        motion_wheel_update(&wheels[WHEEL_RIGHT], WHEEL_RIGHT, right,
                            b_open_loop);

        /* Cast: float speed to whole mm/s; clamped to the field range. */
        status.f.left_mm_s   = packed_to_field(packed_clamp_i32(
            (int32_t) (wheels[WHEEL_LEFT].measured * mm_per_count),
            -SPEED_FIELD_MAX, SPEED_FIELD_MAX), SPEED_FIELD_BITS);
        /* Cast: float speed to whole mm/s; clamped to the field range. */
        status.f.right_mm_s  = packed_to_field(packed_clamp_i32(
            (int32_t) (wheels[WHEEL_RIGHT].measured * mm_per_count),
            -SPEED_FIELD_MAX, SPEED_FIELD_MAX), SPEED_FIELD_BITS);
        status.f.left_stall  = (wheels[WHEEL_LEFT].stall_ms >= STALL_MS);
        status.f.right_stall = (wheels[WHEEL_RIGHT].stall_ms >= STALL_MS);
        status.f.calibrated  = motion_is_calibrated();
        packed_publish(&g_status, status.raw);
        faults_assign(FAULT_MOTOR_STALL,
                      (0u != status.f.left_stall)
                      || (0u != status.f.right_stall));
    }
}

/*!
 * @brief Wait until a move is done, aborted, stalled or timed out.
 *
 * @param[in] p_done      Returns true when the move reached its goal.
 * @param[in] p_ctx       Passed to p_done.
 * @param[in] p_abort     Checked every poll; may be NULL.
 * @param[in] timeout_ms  Give up after this long.
 *
 * @return true if p_done became true; false otherwise. The car is stopped
 *         either way.
 */
static bool
motion_run_until (motion_done_fn_t p_done, void * p_ctx,
                  motion_abort_fn_t p_abort, uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    bool       b_ok  = true;
    bool       b_done;

    vTaskDelay(pdMS_TO_TICKS(MOVE_START_PERIODS * SPEED_PERIOD_MS));
    b_done = p_done(p_ctx);

    while ((!b_done) && b_ok)
    {
        packed_motion_status_t status  = motion_get_status();
        bool                   b_abort = (NULL != p_abort) && (p_abort());
        bool                   b_late  = ((xTaskGetTickCount() - start)
                                          > pdMS_TO_TICKS(timeout_ms));

        if (b_abort || (0u != status.f.left_stall)
            || (0u != status.f.right_stall) || b_late)
        {
            b_ok = false;
        }
        else
        {
            vTaskDelay(pdMS_TO_TICKS(MOVE_POLL_MS));
            b_done = p_done(p_ctx);
        }
    }

    motion_stop();

    return (b_ok);
}

/*!
 * @brief Time allowed for a move: twice the ideal time plus a margin.
 *
 * @param[in] distance_mm  Distance to cover.
 * @param[in] speed_mm_s   Speed (at least 1 mm/s is assumed).
 *
 * @return The timeout in ms.
 */
static uint32_t
motion_timeout_ms (float32_t distance_mm, float32_t speed_mm_s)
{
    float32_t seconds = fabsf(distance_mm)
                        / fmaxf(fabsf(speed_mm_s), MIN_SPEED_MM_S);

    /* Cast: moves are at most a few metres, far below 2^32 ms. */
    return (((uint32_t) (seconds * TIMEOUT_MS_PER_RATE)) + TIMEOUT_MARGIN_MS);
}

/*!
 * @brief Has a "drive a distance" move covered its distance?
 *
 * @param[in] p_ctx  A motion_distance_ctx_t.
 *
 * @return true when done.
 */
static bool
motion_distance_done (void * p_ctx)
{
    /* Cast: motion_drive_distance() passes a motion_distance_ctx_t. */
    motion_distance_ctx_t const * p_move =
        (motion_distance_ctx_t const *) p_ctx;

    return (fabsf(motion_distance_mm() - p_move->start_mm)
            >= p_move->target_mm);
}

/*!
 * @brief Has a spin covered its arc (average of both wheels)?
 *
 * @param[in] p_ctx  A motion_turn_ctx_t.
 *
 * @return true when done.
 */
static bool
motion_turn_done (void * p_ctx)
{
    /* Cast: motion_turn() passes a motion_turn_ctx_t. */
    motion_turn_ctx_t const * p_move = (motion_turn_ctx_t const *) p_ctx;
    int32_t                   left;
    int32_t                   right;
    float32_t                 moved_left;
    float32_t                 moved_right;

    motion_get_counts(&left, &right);
    /* Casts: count differences to float for the averaging below. */
    moved_left  = fabsf((float32_t) (left - p_move->left_start));
    moved_right = fabsf((float32_t) (right - p_move->right_start));

    return (((moved_left + moved_right) * HALF) >= p_move->arc_counts);
}

/*!
 * @brief Wheel counts turned so far (mean of both wheels' movement).
 *
 * @param[in] p_move  The turn.
 *
 * @return Counts.
 */
static float32_t
motion_turned_counts (motion_turn_ctx_t const * p_move)
{
    int32_t left;
    int32_t right;

    motion_get_counts(&left, &right);

    /* Casts: count differences to float for the averaging. */
    return ((fabsf((float32_t) (left - p_move->left_start))
             + fabsf((float32_t) (right - p_move->right_start))) * HALF);
}

/*!
 * @brief motion_turn_until(): the condition after min_counts, or the
 * full turn.
 *
 * @param[in,out] p_ctx  A motion_turn_until_ctx_t.
 *
 * @return true when done.
 */
static bool
motion_turn_until_done (void * p_ctx)
{
    /* Cast: motion_turn_until() passes a motion_turn_until_ctx_t. */
    motion_turn_until_ctx_t * p_move = (motion_turn_until_ctx_t *) p_ctx;
    float32_t const           turned = motion_turned_counts(&p_move->turn);
    bool                      b_done = (turned >= p_move->turn.arc_counts);

    if ((turned >= p_move->min_counts) && (p_move->p_condition()))
    {
        p_move->b_found = true;
        b_done          = true;
    }

    return (b_done);
}

/*!
 * @brief Has a "drive until" move found its target or run out of room?
 *
 * @param[in] p_ctx  A motion_until_ctx_t.
 *
 * @return true when done.
 */
static bool
motion_until_done (void * p_ctx)
{
    /* Cast: motion_drive_until() passes a motion_until_ctx_t. */
    motion_until_ctx_t * p_move = (motion_until_ctx_t *) p_ctx;
    bool                 b_done;

    if (p_move->p_condition())
    {
        p_move->b_found = true;
        b_done          = true;
    }
    else
    {
        b_done = (fabsf(motion_distance_mm() - p_move->start_mm)
                  >= p_move->max_mm);
    }

    return (b_done);
}

/*!
 * @brief Convert a speed to the int16_t that motion_command() takes.
 *
 * @param[in] speed_mm_s  Speed; the motion task clamps it to +-1023 mm/s.
 *
 * @return The speed truncated to whole mm/s.
 */
static int16_t
motion_speed_to_i16 (float32_t speed_mm_s)
{
    float32_t limited = fmaxf(fminf(speed_mm_s, INT16_MAX), INT16_MIN);

    /* Cast: limited is inside the int16_t range. */
    return ((int16_t) limited);
}

/*** end of file ***/
