/** @file motion.h
 *
 * @brief Buddy 2: motors, wheel encoders and PID speed control.
 *
 * Task + ISR design:
 *  - The encoder ISR (channel A rising edge) adds +-1 to a 32-bit count per
 *    wheel. Counts need the full 32 bits: at ~2400 counts/s a 24-bit count
 *    would wrap after ~58 minutes of driving. Tasks read each count with
 *    one aligned 32-bit load (atomic on the M0+); only the ISR writes it.
 *  - Commands arrive as a packed_motion_cmd_t in a length-1 queue written
 *    with xQueueOverwrite: the newest command always wins.
 *  - The motion task runs the PID every SPEED_PERIOD_MS and publishes a
 *    packed_motion_status_t (one 32-bit store).
 */

#ifndef MOTION_H
#define MOTION_H

#include <stdbool.h>
#include <stdint.h>
#include "packed.h"

/* Returns true when a blocking move must stop early. */
typedef bool (*motion_abort_fn_t)(void);

/* Returns true when a blocking "drive until" move has found its target. */
typedef bool (*motion_condition_fn_t)(void);
/* Gives the compass heading (deg, clockwise); false if not available. */
typedef bool (*motion_heading_fn_t)(float32_t * p_deg);

void                   motion_init(void);
void                   motion_start_task(void);
void                   motion_command(packed_motion_mode_t mode,
                                      int16_t left, int16_t right);
void                   motion_stop(void);
void                   motion_emergency_stop(void);
packed_motion_status_t motion_get_status(void);
void                   motion_get_counts(int32_t * p_left, int32_t * p_right);
float32_t              motion_distance_mm(void);
void                   motion_set_calibration(float32_t mm_per_count,
                                              float32_t track_width_mm,
                                              bool b_calibrated);
void                   motion_get_calibration(float32_t * p_mm_per_count,
                                              float32_t * p_track_width_mm);
bool                   motion_is_calibrated(void);
bool                   motion_drive_distance(float32_t distance_mm,
                                             float32_t speed_mm_s,
                                             motion_abort_fn_t p_abort);
void                   motion_set_heading_source(motion_heading_fn_t p_fn);
bool                   motion_turn(float32_t degrees, float32_t speed_mm_s,
                                   motion_abort_fn_t p_abort);
bool                   motion_turn_until(float32_t max_degrees,
                                         float32_t min_degrees,
                                         float32_t speed_mm_s,
                                         motion_condition_fn_t p_condition,
                                         motion_abort_fn_t p_abort);
bool                   motion_drive_until(motion_condition_fn_t p_condition,
                                          float32_t speed_mm_s,
                                          float32_t max_mm,
                                          motion_abort_fn_t p_abort);

#endif /* MOTION_H */

/*** end of file ***/
