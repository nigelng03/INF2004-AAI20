/*
 * ui.h - 2 NeoPixels (GP18, PIO), buzzer (GP22, PWM), buttons GP20/GP21.
 * Used only by the controller task (single owner, so no locking needed).
 */
#ifndef UI_H
#define UI_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { BTN_NONE = 0, BTN_SHORT, BTN_LONG } button_event_t;   /* 2 bits */
typedef enum { BUTTON_GO = 0, BUTTON_CAL = 1 } button_id_t;

/* colours as 0xRRGGBB */
#define UI_OFF    0x000000u
#define UI_RED    0x190000u
#define UI_GREEN  0x001900u
#define UI_BLUE   0x000019u
#define UI_YELLOW 0x141400u
#define UI_PURPLE 0x140014u
#define UI_CYAN   0x001414u

void ui_init(void);
void ui_show(uint32_t rgb);
void ui_blink(uint32_t rgb, uint32_t period_ms);
void ui_beep(uint8_t times, uint16_t ms, uint16_t freq_hz);   /* blocks (vTaskDelay) */
button_event_t ui_button_update(button_id_t b);              /* call every loop */
bool ui_button_pressed(button_id_t b);
bool ui_any_pressed(void);
void ui_wait_go(uint32_t blink_rgb);                         /* blink until GP20 tap */

#endif
