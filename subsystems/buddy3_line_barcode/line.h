/*
 * line.h - Buddy 3: IR line sensing task.
 * Every 10 ms reads the 3 IR sensors (ADC), runs line_logic and publishes a
 * packed 32-bit line_status_t (single writer: this task). The ADC is shared with
 * calibration, so channel select + conversion is guarded by a mutex.
 */
#ifndef LINE_H
#define LINE_H

#include <stdbool.h>
#include "line_logic.h"
#include "packed.h"

void line_init(void);
void line_start_task(void);

line_status_t line_get_status(void);
float line_status_error(line_status_t s);     /* -1..+1 from the 5-bit field */

void line_read_raw(uint16_t raw[3]);          /* thread-safe ADC read */
void line_apply_calibration(const line_calib_t *cal);
bool line_get_calibration(line_calib_t *cal);
void line_request_reset(void);                /* forget steering history */

#endif
