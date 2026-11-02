/*
 * motion.h - Buddy 2: motors, wheel encoders and PID speed control.
 *
 * Task + ISR design
 *  - Encoder ISR (channel A rising edge) adds +-1 to a 32-bit count per wheel.
 *    Counts need the full 32 bits: at ~2400 counts/s a 24-bit count would wrap
 *    after ~58 minutes of driving. The task reads each count with one aligned
 *    32-bit load (atomic on the M0+); only the ISR ever writes it.
 *  - Commands arrive as a packed motion_cmd_t (23 bits) in a length-1 queue
 *    written with xQueueOverwrite: the newest command always wins.
 *  - The motion task runs the PID every SPEED_PERIOD_MS and publishes a packed
 *    motion_status_t (one 32-bit store).
 */
#ifndef MOTION_H
#define MOTION_H

#include <stdbool.h>
#include <stdint.h>
#include "packed.h"

void motion_init(void);
void motion_start_task(void);

/* Speeds in mm/s (MOTION_SPEED) or duty percent (MOTION_DUTY). */
void motion_command(motion_mode_t mode, int16_t left, int16_t right);
void motion_stop(void);
void motion_emergency_stop(void);          /* direct PWM off: hooks and asserts */

motion_status_t motion_get_status(void);
void motion_get_counts(int32_t *left, int32_t *right);
float motion_distance_mm(void);            /* average of both wheels since boot */

/* Self-calibration results (also stored in flash by storage.c). */
void motion_set_calibration(float mm_per_count, float track_width_mm, bool calibrated);
void motion_get_calibration(float *mm_per_count, float *track_width_mm);
bool motion_is_calibrated(void);

/* Blocking moves for the controller task. abort may be NULL.
 * Return false if aborted, timed out or a wheel stalled. */
typedef bool (*motion_abort_fn)(void);
bool motion_drive_distance(float mm, float speed_mm_s, motion_abort_fn abort);
bool motion_turn(float deg, float speed_mm_s, motion_abort_fn abort);   /* + = left */
bool motion_drive_until(bool (*cond)(void), float speed_mm_s, float max_mm,
                        motion_abort_fn abort);

#endif
