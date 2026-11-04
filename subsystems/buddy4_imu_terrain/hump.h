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
 *
 * A side ramp under ONE wheel hardly pitches the car; it rolls it. With two
 * rear wheels and a front ball, lifting one wheel by h tilts the car so that
 * h = track x tan|roll| exactly (the ball distance cancels out), so the
 * lift detector reads the height directly from the roll every sample and
 * keeps the highest value. It is timed in ms, so it also works when the car
 * is pushed by hand with the wheels not turning.
 *
 * Bumps and pushes rock the car by several degrees for a fraction of a second
 * (recorded 2026-11-04: up to 6 deg, more than a ~9 mm ramp gives), so the
 * roll is first averaged over a short window (hump_steady_t), and an event
 * only starts, and its peak only grows, while the roll is steady (the mean
 * change between samples is small).
 */

#define HUMP_STEADY_MAX 32u   /* Longest averaging window, in samples. */

#ifndef HUMP_H
#define HUMP_H

#include <stdbool.h>
#include <stdint.h>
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

/* Roll averaging and steadiness between samples. */
typedef struct
{
    float32_t window[HUMP_STEADY_MAX];   /* Last roll values.          */
    float32_t change[HUMP_STEADY_MAX];   /* Last |roll change| values.  */
    uint8_t   length;                    /* Averaging window, samples.  */
    uint8_t   change_length;             /* Steadiness window, samples. */
    uint8_t   count;                     /* Samples seen (up to MAX).   */
    uint8_t   next;                      /* Ring index.                 */
    float32_t last;
} hump_steady_t;

/* One-wheel (side ramp) detector state between samples. */
typedef struct
{
    float32_t start_mm;
    float32_t end_mm;
    uint32_t  settle_ms;
    uint32_t  min_ms;
    float32_t min_peak_mm;
    float32_t end_fraction;  /* Also ends below this x the peak.     */
    bool      active;
    bool      armed;         /* Below start_mm since the last event. */
    float32_t peak_mm;
    float32_t max_tilt;
    float32_t start_dist;
    uint32_t  start_ms;
    uint32_t  last_high_ms;  /* Last time the lift was above end_mm. */
} hump_lift_t;

void                 hump_init(hump_detector_t * p_hump, float32_t start_deg,
                               float32_t end_deg, float32_t settle_mm);
packed_hump_result_t hump_update(hump_detector_t * p_hump,
                                 float32_t pitch_deg, float32_t distance_mm);

float32_t            hump_lift_mm(float32_t roll_deg, float32_t track_mm);
void                 hump_steady_init(hump_steady_t * p_steady, uint8_t length,
                                      uint8_t change_length);
float32_t            hump_steady_update(hump_steady_t * p_steady,
                                        float32_t roll_deg,
                                        float32_t * p_shake_deg);
void                 hump_lift_init(hump_lift_t * p_lift, float32_t start_mm,
                                    float32_t end_mm, uint32_t settle_ms,
                                    uint32_t min_ms, float32_t min_peak_mm,
                                    float32_t end_fraction);
packed_hump_result_t hump_lift_update(hump_lift_t * p_lift, float32_t lift_mm,
                                      float32_t tilt_deg,
                                      float32_t distance_mm, uint32_t now_ms,
                                      bool b_may_start, bool b_steady);

#endif /* HUMP_H */

/*** end of file ***/
