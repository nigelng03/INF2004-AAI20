#include "ui.h"
#include "FreeRTOS.h"
#include "task.h"
#include "config.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "ws2812.pio.h"

static PIO g_pio = pio0;
static uint g_sm;

/* Button state: press time and whether the long press already fired (packed). */
typedef struct {
    uint32_t down_at_ms;
    uint8_t down : 1;
    uint8_t long_sent : 1;
} button_state_t;
static button_state_t g_btn[2];
static const uint8_t BTN_PIN[2] = {BTN_GO_GP, BTN_CAL_GP};

static uint32_t g_blink_at;
static bool g_blink_on;

static uint32_t now_ms(void) {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void ui_init(void) {
    uint offset = pio_add_program(g_pio, &ws2812_program);
    g_sm = (uint)pio_claim_unused_sm(g_pio, true);
    ws2812_program_init(g_pio, g_sm, offset, NEOPIXEL_GP, 800000.0f);

    gpio_set_function(BUZZER_GP, GPIO_FUNC_PWM);
    pwm_set_gpio_level(BUZZER_GP, 0);
    pwm_set_enabled(pwm_gpio_to_slice_num(BUZZER_GP), true);

    for (int i = 0; i < 2; i++) {
        gpio_init(BTN_PIN[i]);
        gpio_set_dir(BTN_PIN[i], GPIO_IN);
        gpio_pull_up(BTN_PIN[i]);
    }
    ui_show(UI_OFF);
}

void ui_show(uint32_t rgb) {
    uint32_t r = (rgb >> 16) & 0xFF, g = (rgb >> 8) & 0xFF, b = rgb & 0xFF;
    uint32_t grb = (g << 16) | (r << 8) | b;           /* WS2812 wants GRB */
    for (int i = 0; i < 2; i++) {
        pio_sm_put_blocking(g_pio, g_sm, grb << 8u);
    }
}

void ui_blink(uint32_t rgb, uint32_t period_ms) {
    uint32_t t = now_ms();
    if (t - g_blink_at >= period_ms) {
        g_blink_at = t;
        g_blink_on = !g_blink_on;
        ui_show(g_blink_on ? rgb : UI_OFF);
    }
}

void ui_beep(uint8_t times, uint16_t ms, uint16_t freq_hz) {
    uint slice = pwm_gpio_to_slice_num(BUZZER_GP);
    uint32_t wrap = clock_get_hz(clk_sys) / 64u / freq_hz;   /* clkdiv 64 */
    pwm_set_clkdiv(slice, 64.0f);
    pwm_set_wrap(slice, (uint16_t)(wrap > 65535 ? 65535 : wrap));
    for (uint8_t i = 0; i < times; i++) {
        pwm_set_gpio_level(BUZZER_GP, (uint16_t)(wrap / 8));
        vTaskDelay(pdMS_TO_TICKS(ms));
        pwm_set_gpio_level(BUZZER_GP, 0);
        vTaskDelay(pdMS_TO_TICKS(120));
    }
}

bool ui_button_pressed(button_id_t b) {
    return !gpio_get(BTN_PIN[b]);
}

bool ui_any_pressed(void) {
    return ui_button_pressed(BUTTON_GO) || ui_button_pressed(BUTTON_CAL);
}

button_event_t ui_button_update(button_id_t b) {
    button_state_t *s = &g_btn[b];
    bool pressed = ui_button_pressed(b);
    uint32_t t = now_ms();
    if (pressed && !s->down) {
        s->down = 1;
        s->long_sent = 0;
        s->down_at_ms = t;
    } else if (pressed && !s->long_sent && t - s->down_at_ms >= LONG_PRESS_MS) {
        s->long_sent = 1;
        ui_show(UI_BLUE);                                  /* "let go now" */
        ui_beep(1, 300, 2500);
    } else if (!pressed && s->down) {
        s->down = 0;
        return s->long_sent ? BTN_LONG : BTN_SHORT;
    }
    return BTN_NONE;
}

void ui_wait_go(uint32_t blink_rgb) {
    while (!ui_button_pressed(BUTTON_GO)) {
        ui_blink(blink_rgb, 250);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    while (ui_button_pressed(BUTTON_GO)) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    g_btn[BUTTON_GO].down = 0;
    ui_show(UI_OFF);
}
