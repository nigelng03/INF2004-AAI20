/** @file gpio_irq.c
 *
 * @brief Owns the single GPIO interrupt callback and dispatches each pin's
 * edges to the handler registered for that pin.
 */

#include <stdbool.h>
#include <stddef.h>
#include "gpio_irq.h"
#include "hardware/gpio.h"

#define GPIO_PIN_COUNT 30u   /* RP2040 user GPIOs GP0..GP29. */

static gpio_irq_handler_t g_handlers[GPIO_PIN_COUNT];
static bool               gb_installed;

static void gpio_irq_dispatch_isr(uint gpio, uint32_t events);

/*!
 * @brief Register a handler for one pin and enable the given edge events.
 *
 * @param[in] gpio       The pin number, 0..29.
 * @param[in] events     GPIO_IRQ_EDGE_RISE and/or GPIO_IRQ_EDGE_FALL.
 * @param[in] p_handler  The function called from the interrupt.
 */
void
gpio_irq_attach (uint gpio, uint32_t events, gpio_irq_handler_t p_handler)
{
    if (gpio < GPIO_PIN_COUNT)
    {
        g_handlers[gpio] = p_handler;

        if (!gb_installed)
        {
            gpio_set_irq_enabled_with_callback(gpio, events, true,
                                               gpio_irq_dispatch_isr);
            gb_installed = true;
        }
        else
        {
            gpio_set_irq_enabled(gpio, events, true);
        }
    }
}

/*!
 * @brief The SDK's GPIO callback: runs in interrupt context.
 *
 * @param[in] gpio    The pin that interrupted.
 * @param[in] events  The edge events seen on it.
 */
static void
gpio_irq_dispatch_isr (uint gpio, uint32_t events)
{
    if ((gpio < GPIO_PIN_COUNT) && (NULL != g_handlers[gpio]))
    {
        g_handlers[gpio](gpio, events);
    }
}

/*** end of file ***/
