/*
 * scanner.h - Buddy 5: ultrasonic + servo: obstacle watch, profiling scan, bypass.
 *
 * ISR -> task: the ECHO pin interrupts on both edges; the falling edge sends the
 * pulse width (us, clamped to 16 bits) to the waiting task with a FreeRTOS task
 * notification (eSetValueWithOverwrite). No busy-waiting on the echo.
 * The scanner task pings every PING_PERIOD_MS and publishes a packed
 * obstacle_status_t. The ultrasonic is shared with the controller's scan, so a
 * mutex guards each ping.
 */
#ifndef SCANNER_H
#define SCANNER_H

#include <stdbool.h>
#include "packed.h"

void scanner_init(void);
void scanner_start_task(void);

obstacle_status_t scanner_get_status(void);

/* One ping, max_cm range. Returns cm, or DISTANCE_NONE_CM if nothing in range. */
uint16_t scanner_ping_cm(uint16_t max_cm);

void scanner_point(int deg);                         /* calm move, + = left */

/* Blocking (controller task): coarse + fine sweep. */
obstacle_profile_t scanner_scan(int16_t *left_extent_cm, int16_t *right_extent_cm);

/* Blocking: drive around on the profile's side and find the line again. */
bool scanner_bypass(const obstacle_profile_t *p, int16_t left_extent_cm,
                    int16_t right_extent_cm, bool (*abort)(void));

#endif
