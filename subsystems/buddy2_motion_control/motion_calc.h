/*
 * motion_calc.h - self-calibration maths (pure C, host-tested).
 * Distance per count from an ultrasonic wall approach; track width from the two
 * headings 180 deg apart where the line passes under a sensor while spinning.
 */
#ifndef MOTION_CALC_H
#define MOTION_CALC_H

#include <stdint.h>
#include <stdbool.h>

/* Returns 0 if invalid (moved < min_travel_cm or no counts). */
float mm_per_count_from(float d0_cm, float d1_cm, float counts, float min_travel_cm);

/* Incremental black-run tracker over (count, is_black) samples. */
typedef struct {
    bool in_run;
    uint16_t run_len;
    float run_start, run_end;
    uint8_t found;
    float mids[2];
} run_tracker_t;

void run_tracker_init(run_tracker_t *t);
/* Returns the number of complete black runs found so far (max 2). */
uint8_t run_tracker_add(run_tracker_t *t, float count, bool black, uint16_t min_run);

/* Spinning on the spot 180 deg moves each wheel pi * W / 2. */
float track_width_from(float counts_for_180, float mm_per_count);

#endif
