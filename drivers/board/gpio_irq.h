/*
 * gpio_irq.h - the Pico SDK allows one GPIO interrupt callback per core, so this
 * module owns it and routes each pin's edges to the right driver ISR:
 * encoders (motion.c), barcode edges (barcode.c), ultrasonic echo (scanner.c).
 */
#ifndef GPIO_IRQ_H
#define GPIO_IRQ_H

#include <stdint.h>
#include "pico/types.h"

typedef void (*gpio_isr_t)(uint gpio, uint32_t events);

/* Register a handler for one pin and enable the given edge events. */
void gpio_irq_attach(uint gpio, uint32_t events, gpio_isr_t handler);

#endif
