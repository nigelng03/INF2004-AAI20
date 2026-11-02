/*
 * hump.h - hump detection from pitch and distance (pure C, host-tested).
 * Height = integral of sin(pitch) over distance travelled, so it needs the
 * encoders' mm-per-count calibration rather than double-integrating acceleration.
 */
#ifndef HUMP_H
#define HUMP_H

#include <stdbool.h>
#include "packed.h"

typedef struct {
    float start_deg, end_deg, settle_mm;
    bool active;
    bool have_last;
    float last_dist, height_mm, peak_mm, max_pitch, start_dist, flat_mm;
    float max_up, max_down;          /* most nose-up / nose-down pitch in this event */
} hump_detector_t;

/* A hump must CLIMB (nose up >= start_deg) and then DESCEND (nose down
 * >= start_deg) before levelling out. A speed-up or braking blip reads as a
 * one-sided tilt and is rejected. (imu.c also requires HUMP_MIN_PEAK_MM.) */

void hump_init(hump_detector_t *h, float start_deg, float end_deg, float settle_mm);

/* Feed one sample. Returns a packed result with .f.valid = 1 when a hump ends. */
hump_result_t hump_update(hump_detector_t *h, float pitch_deg, float distance_mm);

#endif
