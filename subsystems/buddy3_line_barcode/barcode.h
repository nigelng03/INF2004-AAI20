/*
 * barcode.h - Buddy 3: barcode capture and decoding on the outer IR sensor's D0.
 *
 * ISR -> task: every edge is packed into 16 bits
 *     bit 15     level of the element that just ENDED (1 = black bar)
 *     bits 0-14  its width in 8 us units (0..32767 -> up to 262 ms; a 9 mm wide
 *                bar at 35 mm/s still fits)
 * and sent through a FreeRTOS stream buffer (built for one ISR writer and one
 * task reader). After BARCODE_QUIET_MS without edges the task decodes the
 * element list (code39.c) and posts an EVT_BARCODE to the controller.
 */
#ifndef BARCODE_H
#define BARCODE_H

#include <stdbool.h>
#include "packed.h"

void barcode_init(void);
void barcode_start_task(void);
bool barcode_busy(void);                 /* a capture is in progress */
nav_cmd_t barcode_command_for(const barcode_result_t *r);

#endif
