/** @file motion_calc.h
 *
 * @brief Self-calibration maths (pure C, host-tested).
 *
 * Distance per count from an ultrasonic wall approach; track width from the
 * two headings 180 deg apart where the line passes under a sensor while the
 * car spins.
 */

#ifndef MOTION_CALC_H
#define MOTION_CALC_H

#include <stdbool.h>
#include <stdint.h>
#include "packed.h"

#define MOTION_CALC_RUNS 2u          /* Black runs needed for one spin. */

/* Incremental black-run tracker over (count, is_black) samples. */
typedef struct
{
    bool      in_run;
    uint16_t  run_len;
    float32_t run_start;
    float32_t run_end;
    uint8_t   found;
    float32_t mids[MOTION_CALC_RUNS];
} motion_calc_tracker_t;

float32_t motion_calc_mm_per_count(float32_t start_cm, float32_t end_cm,
                                   float32_t counts,
                                   float32_t min_travel_cm);
void      motion_calc_tracker_init(motion_calc_tracker_t * p_tracker);
uint8_t   motion_calc_tracker_add(motion_calc_tracker_t * p_tracker,
                                  float32_t count, bool b_black,
                                  uint16_t min_run);
float32_t motion_calc_track_width(float32_t counts_for_180,
                                  float32_t mm_per_count);

#endif /* MOTION_CALC_H */

/*** end of file ***/
