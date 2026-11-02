#include "barcode.h"
#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "task.h"
#include "code39.h"
#include "config.h"
#include "controller.h"
#include "gpio_irq.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"

#define MAX_ELEMENTS 96

static StreamBufferHandle_t g_edges;
static volatile uint32_t g_last_edge_us;   /* ISR writes, ISR reads */
static volatile bool g_busy;

static void barcode_isr(uint gpio, uint32_t events) {
    (void)gpio;
    uint32_t now = time_us_32();
    uint32_t width_8us = (now - g_last_edge_us) >> 3;
    g_last_edge_us = now;
    /* A rising edge ends a low element; a falling edge ends a high element. */
    uint16_t ended_level = (events & GPIO_IRQ_EDGE_RISE) ? 0u : 1u;
    if (width_8us > 0x7FFF) width_8us = 0x7FFF;
    uint16_t packed = (uint16_t)((ended_level << 15) | width_8us);
    BaseType_t woken = pdFALSE;
    xStreamBufferSendFromISR(g_edges, &packed, sizeof packed, &woken);
    portYIELD_FROM_ISR(woken);
}

void barcode_init(void) {
    gpio_init(BARCODE_GP);
    gpio_set_dir(BARCODE_GP, GPIO_IN);
    g_edges = xStreamBufferCreate(MAX_ELEMENTS * sizeof(uint16_t), sizeof(uint16_t));
    configASSERT(g_edges);
}

bool barcode_busy(void) {
    return g_busy;
}

/* What each decoded letter means is not known yet (ask the course). Only single
 * letters L/R/S/U/X are mapped; the track's "Z" and "Y" are reported only. */
nav_cmd_t barcode_command_for(const barcode_result_t *r) {
    if (!r->f.valid || r->f.length != 1) return NAV_NONE;
    switch (code39_char((uint8_t)r->f.c0)) {
        case 'L': return NAV_LEFT;
        case 'R': return NAV_RIGHT;
        case 'S': return NAV_STRAIGHT;
        case 'U': return NAV_UTURN;
        case 'X': return NAV_STOP;
        default:  return NAV_NONE;
    }
}

static void decode_and_post(uint16_t *elems, uint16_t n) {
    /* Build widths starting at the first black bar; drop the idle gap before it. */
    uint16_t widths[MAX_ELEMENTS];
    uint16_t count = 0;
    bool started = false;
    for (uint16_t i = 0; i < n; i++) {
        bool black = (elems[i] >> 15) == BARCODE_BLACK_LEVEL;
        if (!started && !black) continue;
        started = true;
        widths[count++] = (uint16_t)(elems[i] & 0x7FFF);  /* stays in 8 us units:   */
    }                                                     /* decoding uses ratios  */
    if (count % 2 == 0 && count > 0) count--;       /* must end on a bar */
    count = code39_merge_glitches(widths, count, BARCODE_MIN_ELEMENT_US / 8u);
    if (count < 9) return;                           /* a line crossing or noise */

    uint8_t symbols[3];
    int len = code39_decode(widths, count, BARCODE_MIN_RATIO_X10, symbols, 3);
    barcode_result_t r = { .raw = 0 };
    if (len >= 1) {
        r.f.valid = 1;
        r.f.length = (uint32_t)len;
        r.f.c0 = symbols[0];
        r.f.c1 = len > 1 ? symbols[1] : CODE39_NO_SYMBOL;
        r.f.c2 = len > 2 ? symbols[2] : CODE39_NO_SYMBOL;
        r.f.command = barcode_command_for(&r);
    }
    controller_event_t e = { .raw = 0 };
    e.f.type = EVT_BARCODE;
    e.f.payload = r.raw & 0x0FFFFFFFu;               /* 24 bits used */
    controller_post_event(e);
}

static void barcode_task(void *arg) {
    (void)arg;
    uint16_t elems[MAX_ELEMENTS];
    uint16_t n = 0;
    /* The ISR calls FreeRTOS, so only enable it once the scheduler is running. */
    g_last_edge_us = time_us_32();
    gpio_irq_attach(BARCODE_GP, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, barcode_isr);
    for (;;) {
        uint16_t e;
        size_t got = xStreamBufferReceive(g_edges, &e, sizeof e,
                                          n ? pdMS_TO_TICKS(BARCODE_QUIET_MS) : portMAX_DELAY);
        if (got == sizeof e) {
            g_busy = true;
            if (n < MAX_ELEMENTS) elems[n++] = e;
            continue;
        }
        /* quiet: the element still in progress is the trailing white, not needed */
        decode_and_post(elems, n);
        n = 0;
        g_busy = false;
    }
}

void barcode_start_task(void) {
    BaseType_t ok = xTaskCreate(barcode_task, "barcode", 1024, NULL, PRIO_BARCODE, NULL);
    configASSERT(ok == pdPASS);
}
