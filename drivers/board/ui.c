/** @file ui.c
 *
 * @brief NeoPixel LEDs, buzzer and the two push buttons (tap / hold).
 */

#include "ui.h"
#include "FreeRTOS.h"
#include "task.h"
#include "config.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "ws2812.pio.h"

#define LED_COUNT          2u
#define WS2812_FREQ_HZ     800000.0f
#define BUZZER_CLKDIV      64u
#define BUZZER_CLKDIV_F    64.0f
#define PWM_MAX_WRAP       65535u
#define BUZZER_DUTY_DIV    8u        /* 1/8 duty: quieter, still clear. */
#define BEEP_GAP_MS        120u
#define BUTTON_POLL_MS     20u
#define BLINK_PERIOD_MS    250u
#define COLOUR_BYTE_MASK   0xFFu
#define WS2812_SHIFT       8u        /* The PIO program takes 24 bits << 8. */

/* Button state: press time and whether the long press already fired. */
typedef struct
{
    uint32_t down_at_ms;
    uint8_t  down      : 1;
    uint8_t  long_sent : 1;
} ui_button_state_t;

static PIO               gp_pio = pio0;
static uint              g_state_machine;
static ui_button_state_t g_buttons[UI_BUTTON_COUNT];
static uint8_t const     g_button_pins[UI_BUTTON_COUNT] =
{
    BTN_GO_GP, BTN_CAL_GP
};
static uint32_t          g_blink_at_ms;
static bool              gb_blink_on;

static uint32_t ui_now_ms(void);
static void     ui_put(uint32_t rgb);

/*!
 * @brief Set up the LED PIO program, the buzzer PWM and the buttons.
 */
void
ui_init (void)
{
    uint offset = pio_add_program(gp_pio, &ws2812_program);

    /* Cast: pio_claim_unused_sm() panics instead of returning -1 when
     * required is true, so the value is a valid state machine 0..3.
     */
    g_state_machine = (uint) pio_claim_unused_sm(gp_pio, true);
    ws2812_program_init(gp_pio, g_state_machine, offset, NEOPIXEL_GP,
                        WS2812_FREQ_HZ);

    gpio_set_function(BUZZER_GP, GPIO_FUNC_PWM);
    pwm_set_gpio_level(BUZZER_GP, 0u);
    pwm_set_enabled(pwm_gpio_to_slice_num(BUZZER_GP), true);

    for (uint32_t index = 0u; index < UI_BUTTON_COUNT; index++)
    {
        gpio_init(g_button_pins[index]);
        gpio_set_dir(g_button_pins[index], GPIO_IN);
        gpio_pull_up(g_button_pins[index]);
    }

    ui_show(UI_OFF);
}

/*!
 * @brief Show one colour on both LEDs.
 *
 * @param[in] rgb  The colour as 0xRRGGBB.
 */
void
ui_show (uint32_t rgb)
{
    uint32_t red   = (rgb >> 16u) & COLOUR_BYTE_MASK;
    uint32_t green = (rgb >> 8u) & COLOUR_BYTE_MASK;
    uint32_t blue  = rgb & COLOUR_BYTE_MASK;
    uint32_t grb   = (green << 16u) | (red << 8u) | blue;  /* WS2812 order. */

    for (uint32_t index = 0u; index < LED_COUNT; index++)
    {
        pio_sm_put_blocking(gp_pio, g_state_machine, grb << WS2812_SHIFT);
    }
}

/*!
 * @brief Send one LED's colour (the LEDs take them in order; a pause
 * longer than 50 us starts again at the first).
 *
 * @param[in] rgb  0xRRGGBB.
 */
static void
ui_put (uint32_t rgb)
{
    uint32_t red   = (rgb >> 16u) & COLOUR_BYTE_MASK;
    uint32_t green = (rgb >> 8u) & COLOUR_BYTE_MASK;
    uint32_t blue  = rgb & COLOUR_BYTE_MASK;

    pio_sm_put_blocking(gp_pio, g_state_machine,
                        ((green << 16u) | (red << 8u) | blue) << WS2812_SHIFT);
}

/*!
 * @brief Toggle the LEDs between a colour and off every period.
 *
 * @param[in] rgb        The colour as 0xRRGGBB.
 * @param[in] period_ms  Time between toggles.
 */
void
ui_blink (uint32_t rgb, uint32_t period_ms)
{
    uint32_t now_ms = ui_now_ms();

    if ((now_ms - g_blink_at_ms) >= period_ms)
    {
        g_blink_at_ms = now_ms;
        gb_blink_on   = !gb_blink_on;
        ui_show(gb_blink_on ? rgb : UI_OFF);
    }
}

/*!
 * @brief Blink the first LED and show a steady colour on the second (idle:
 * the second LED shows what the barcode sensor sees).
 *
 * @param[in] rgb         The first LED's blink colour.
 * @param[in] period_ms   Half the blink period.
 * @param[in] second_rgb  The second LED's colour.
 */
void
ui_blink_with (uint32_t rgb, uint32_t period_ms, uint32_t second_rgb)
{
    uint32_t const now_ms = ui_now_ms();

    if ((now_ms - g_blink_at_ms) >= period_ms)
    {
        g_blink_at_ms = now_ms;
        gb_blink_on   = !gb_blink_on;
    }

    ui_put(gb_blink_on ? rgb : UI_OFF);
    ui_put(second_rgb);
}

/*!
 * @brief Beep a number of times (blocks the calling task).
 *
 * @param[in] times        Number of beeps.
 * @param[in] duration_ms  Length of each beep.
 * @param[in] freq_hz      Tone frequency.
 */
void
ui_beep (uint8_t times, uint16_t duration_ms, uint16_t freq_hz)
{
    uint     slice = pwm_gpio_to_slice_num(BUZZER_GP);
    uint32_t wrap  = (clock_get_hz(clk_sys) / BUZZER_CLKDIV) / freq_hz;

    if (wrap > PWM_MAX_WRAP)
    {
        wrap = PWM_MAX_WRAP;
    }

    pwm_set_clkdiv(slice, BUZZER_CLKDIV_F);
    /* Cast: wrap was limited to 65535 above. */
    pwm_set_wrap(slice, (uint16_t) wrap);

    for (uint8_t count = 0u; count < times; count++)
    {
        /* Cast: wrap / 8 is below 65536. */
        pwm_set_gpio_level(BUZZER_GP, (uint16_t) (wrap / BUZZER_DUTY_DIV));
        vTaskDelay(pdMS_TO_TICKS(duration_ms));
        pwm_set_gpio_level(BUZZER_GP, 0u);
        vTaskDelay(pdMS_TO_TICKS(BEEP_GAP_MS));
    }
}

/*!
 * @brief Is a button held down right now (active low)?
 *
 * @param[in] button  Which button.
 *
 * @return true while it is pressed.
 */
bool
ui_button_pressed (ui_button_t button)
{
    return (!gpio_get(g_button_pins[button]));
}

/*!
 * @brief Is either button held down right now?
 *
 * @return true while GO or CAL is pressed.
 */
bool
ui_any_pressed (void)
{
    return ((ui_button_pressed(UI_BUTTON_GO))
            || (ui_button_pressed(UI_BUTTON_CAL)));
}

/*!
 * @brief Track one button; call every control loop.
 *
 * A hold of LONG_PRESS_MS lights the LEDs blue and beeps ("let go now").
 *
 * @param[in] button  Which button.
 *
 * @return UI_PRESS_SHORT or UI_PRESS_LONG once, when it is released.
 */
ui_press_t
ui_button_update (ui_button_t button)
{
    ui_button_state_t * p_state   = &g_buttons[button];
    bool                b_pressed = ui_button_pressed(button);
    uint32_t            now_ms    = ui_now_ms();
    ui_press_t          press     = UI_PRESS_NONE;

    if (b_pressed && (0u == p_state->down))
    {
        p_state->down       = 1u;
        p_state->long_sent  = 0u;
        p_state->down_at_ms = now_ms;
    }
    else if (b_pressed && (0u == p_state->long_sent)
             && ((now_ms - p_state->down_at_ms) >= LONG_PRESS_MS))
    {
        p_state->long_sent = 1u;
        ui_show(UI_BLUE);
        ui_beep(1u, 300u, 2500u);
    }
    else if ((!b_pressed) && (0u != p_state->down))
    {
        p_state->down = 0u;
        press = (0u != p_state->long_sent) ? UI_PRESS_LONG : UI_PRESS_SHORT;
    }
    else
    {
        /* No change. */
    }

    return (press);
}

/*!
 * @brief Blink until the GO button is tapped, then wait for its release.
 *
 * @param[in] blink_rgb  The colour to blink while waiting.
 */
void
ui_wait_go (uint32_t blink_rgb)
{
    while (!ui_button_pressed(UI_BUTTON_GO))
    {
        ui_blink(blink_rgb, BLINK_PERIOD_MS);
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }

    while (ui_button_pressed(UI_BUTTON_GO))
    {
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }

    g_buttons[UI_BUTTON_GO].down = 0u;
    ui_show(UI_OFF);
}

/*!
 * @brief Milliseconds since the scheduler started.
 *
 * @return The FreeRTOS tick count in ms.
 */
static uint32_t
ui_now_ms (void)
{
    /* Cast: TickType_t is 32-bit here (configUSE_16_BIT_TICKS 0). */
    return ((uint32_t) (xTaskGetTickCount() * portTICK_PERIOD_MS));
}

/*** end of file ***/
