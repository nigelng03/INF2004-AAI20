/** @file scanner.h
 *
 * @brief Buddy 5: ultrasonic + servo: obstacle watch, profiling scan,
 * bypass.
 *
 * ISR to task: the ECHO pin interrupts on both edges; the falling edge sends
 * the pulse width (us, clamped to 16 bits) to the waiting task with a
 * FreeRTOS task notification (eSetValueWithOverwrite). No busy-waiting on
 * the echo. The scanner task pings every PING_PERIOD_MS and publishes a
 * packed obstacle status. The ultrasonic is shared with the controller's
 * scan, so a mutex guards each ping.
 */

#ifndef SCANNER_H
#define SCANNER_H

#include <stdbool.h>
#include "motion.h"
#include "obstacle_profile.h"
#include "packed.h"

void                      scanner_init(void);
void                      scanner_start_task(void);
packed_obstacle_status_t  scanner_get_status(void);
uint16_t                  scanner_ping_cm(uint16_t max_cm);
void                      scanner_point(int32_t degrees);
packed_obstacle_profile_t scanner_scan(obstacle_profile_detail_t * p_detail);
uint8_t                   scanner_last_scan(
                              obstacle_profile_point_t * p_points,
                              uint8_t max_count);
bool scanner_bypass(packed_obstacle_profile_t const * p_profile,
                    obstacle_profile_detail_t const * p_detail,
                    motion_abort_fn_t p_abort);

#endif /* SCANNER_H */

/*** end of file ***/
