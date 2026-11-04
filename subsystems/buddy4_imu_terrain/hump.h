/** @file hump.h
 *
 * @brief Hump detection from pitch and distance (pure C, host-tested).
 *
 * Height = integral of sin(pitch) over distance travelled, so it needs the
 * encoders' mm-per-count calibration rather than double-integrating the
 * acceleration.
 *
 * A hump must CLIMB (nose up >= start_deg) and then DESCEND (nose down
 * >= start_deg) before levelling out. A speed-up or braking blip reads as a
 * one-sided tilt and is rejected. (imu.c also requires HUMP_MIN_PEAK_MM.)
 */

#ifndef HUMP_H
#define HUMP_H

#include <stdbool.h>
#include "packed.h"

/* Detector state between samples. */
typedef struct
{
    float32_t start_deg;
    float32_t end_deg;
    float32_t settle_mm;
    bool      active;
    bool      have_last;
    float32_t last_dist;
    float32_t height_mm;
    float32_t peak_mm;
    float32_t max_pitch;
    float32_t start_dist;
    float32_t flat_mm;
    float32_t max_up;       /* Most nose-up pitch in this event.   */
    float32_t max_down;     /* Most nose-down pitch in this event. */
} hump_detector_t;

void                 hump_init(hump_detector_t * p_hump, float32_t start_deg,
                               float32_t end_deg, float32_t settle_mm);
packed_hump_result_t hump_update(hump_detector_t * p_hump,
                                 float32_t pitch_deg, float32_t distance_mm);

#endif /* HUMP_H */

/*** end of file ***/
