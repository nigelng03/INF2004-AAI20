/*
 * controller.h - Vehicle Controller: mission state machine (FreeRTOS task, 10 ms).
 *
 * Inputs (all packed 32-bit): line_status_t, obstacle_status_t, imu_status_t,
 * motion_status_t (read with single loads) and controller_event_t messages from
 * the event queue (barcode, hump, collision, junction, remote command), which
 * tasks AND ISRs may post. Output: motion commands + a packed controller_status_t.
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

void controller_init(void);
void controller_start_task(void);

bool controller_post_event(controller_event_t e);            /* from a task */
bool controller_post_event_from_isr(controller_event_t e);   /* from an ISR */

controller_status_t controller_get_status(void);
const char *controller_calibration_report(void);   /* last motion calibration */

#endif
