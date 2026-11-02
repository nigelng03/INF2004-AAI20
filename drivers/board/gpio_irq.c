#include "gpio_irq.h"
#include "hardware/gpio.h"

static gpio_isr_t g_handlers[30];
static bool g_installed;

static void dispatch(uint gpio, uint32_t events) {
    if (gpio < 30 && g_handlers[gpio]) {
        g_handlers[gpio](gpio, events);
    }
}

void gpio_irq_attach(uint gpio, uint32_t events, gpio_isr_t handler) {
    g_handlers[gpio] = handler;
    if (!g_installed) {
        gpio_set_irq_enabled_with_callback(gpio, events, true, dispatch);
        g_installed = true;
    } else {
        gpio_set_irq_enabled(gpio, events, true);
    }
}
