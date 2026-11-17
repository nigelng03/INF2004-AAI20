/** @file ui.h
 *
 * @brief 2 NeoPixels (GP18, PIO), buzzer (GP22, PWM), buttons GP20/GP21.
 *
 * Used only by the controller task (single owner, so no locking needed).
 */

#ifndef UI_H
#define UI_H

#include <stdbool.h>
#include <stdint.h>

/* What a button did since the last update: 3 values -> 2 bits. */
typedef enum
{
    UI_PRESS_NONE = 0,
    UI_PRESS_SHORT,
    UI_PRESS_LONG
} ui_press_t;

/* The two buttons. */
typedef enum
{
    UI_BUTTON_GO = 0,
    UI_BUTTON_CAL,
    UI_BUTTON_COUNT
} ui_button_t;

/* Colours as 0xRRGGBB. */
#define UI_OFF    0x000000u
#define UI_RED    0x190000u
#define UI_GREEN  0x001900u
#define UI_BLUE   0x000019u
#define UI_YELLOW 0x141400u
#define UI_PURPLE 0x140014u
#define UI_CYAN   0x001414u
#define UI_WHITE  0x0F0F0Fu

void       ui_init(void);
void       ui_show(uint32_t rgb);
void       ui_blink(uint32_t rgb, uint32_t period_ms);
void       ui_blink_with(uint32_t rgb, uint32_t period_ms,
                         uint32_t second_rgb);
void       ui_beep(uint8_t times, uint16_t duration_ms, uint16_t freq_hz);
ui_press_t ui_button_update(ui_button_t button);
bool       ui_button_pressed(ui_button_t button);
bool       ui_any_pressed(void);
void       ui_wait_go(uint32_t blink_rgb);

#endif /* UI_H */

/*** end of file ***/
