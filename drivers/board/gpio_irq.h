/** @file gpio_irq.h
 *
 * @brief The Pico SDK allows one GPIO interrupt callback per core, so this
 * module owns it and routes each pin's edges to the right driver ISR:
 * encoders (motion.c), barcode edges (barcode.c), ultrasonic echo
 * (scanner.c).
 */

#ifndef GPIO_IRQ_H
#define GPIO_IRQ_H

#include <stdint.h>
#include "pico/types.h"

/* An edge handler. The parameter types are fixed by the Pico SDK callback
 * (the SDK's 'uint'), see docs/coding_standard.md.
 */
typedef void (*gpio_irq_handler_t)(uint gpio, uint32_t events);

void gpio_irq_attach(uint gpio, uint32_t events,
                     gpio_irq_handler_t p_handler);

#endif /* GPIO_IRQ_H */

/*** end of file ***/
