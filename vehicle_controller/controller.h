/** @file controller.h
 *
 * @brief Vehicle Controller: mission state machine (FreeRTOS task, 10 ms).
 *
 * Inputs (all packed 32-bit): line, obstacle, IMU and motion status (read
 * with single loads) and controller events from the event queue (barcode,
 * hump, collision, junction, remote command), which tasks AND ISRs may
 * post. Output: motion commands + a packed controller status.
 *
 * States: IDLE (blink yellow/red) -> FOLLOW (green) -> LOST (cyan) / AVOID
 * (purple) -> STOPPED (red); CALIBRATING (blue) during calibrations.
 * Buttons: GP21 = line calibration, hold GP21 = motion self-calibration,
 * GP20 = start, hold GP20 = motor check, any button while driving = stop.
 */

#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdbool.h>
#include "packed.h"

void                       controller_init(void);
void                       controller_start_task(void);
void                       controller_request_stop(void);
bool                       controller_post_event(
                               packed_controller_event_t event);
bool                       controller_post_event_wait(
                               packed_controller_event_t event,
                               uint32_t timeout_ms);
bool                       controller_post_event_from_isr(
                               packed_controller_event_t event);
packed_controller_status_t controller_get_status(void);
char const *               controller_calibration_report(void);

#endif /* CONTROLLER_H */

/*** end of file ***/
