/** @file line.h
 *
 * @brief Buddy 3: IR line sensing task.
 *
 * Every 10 ms the task reads the 3 IR sensors (ADC), runs line_logic and
 * publishes a packed 32-bit line status (single writer: this task). The ADC
 * is shared with calibration, so channel select + conversion is guarded by
 * a mutex.
 */

#ifndef LINE_H
#define LINE_H

#include <stdbool.h>
#include "line_logic.h"
#include "packed.h"

void                 line_init(void);
void                 line_start_task(void);
packed_line_status_t line_get_status(void);
float32_t            line_status_error(packed_line_status_t status);
int32_t              line_status_error_raw(packed_line_status_t status);
void                 line_read_raw(uint16_t * p_raw);
uint16_t             line_read_outer(void);
void                 line_apply_calibration(line_logic_calib_t const * p_cal);
bool                 line_get_calibration(line_logic_calib_t * p_cal);
void                 line_request_reset(void);

#endif /* LINE_H */

/*** end of file ***/
