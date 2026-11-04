/** @file hump.c
 *
 * @brief Hump detector: integrates sin(pitch) over the distance driven.
 */

#include <math.h>
#include "hump.h"

#define DEG2RAD        0.017453292f
#define ROUND_HALF     0.5f
#define LENGTH_UNIT_MM 4.0f
#define BYTE_MAX       255
#define PITCH_MAX      63

/*!
 * @brief Reset a detector.
 *
 * @param[out] p_hump     The detector.
 * @param[in]  start_deg  |pitch| that starts an event.
 * @param[in]  end_deg    |pitch| below which the car counts as level.
 * @param[in]  settle_mm  Level distance that ends an event.
 */
void
hump_init (hump_detector_t * p_hump, float32_t start_deg, float32_t end_deg,
           float32_t settle_mm)
{
    p_hump->start_deg  = start_deg;
    p_hump->end_deg    = end_deg;
    p_hump->settle_mm  = settle_mm;
    p_hump->active     = false;
    p_hump->have_last  = false;
    p_hump->last_dist  = 0.0f;
    p_hump->height_mm  = 0.0f;
    p_hump->peak_mm    = 0.0f;
    p_hump->max_pitch  = 0.0f;
    p_hump->start_dist = 0.0f;
    p_hump->flat_mm    = 0.0f;
    p_hump->max_up     = 0.0f;
    p_hump->max_down   = 0.0f;
}

/*!
 * @brief Feed one sample.
 *
 * @param[in,out] p_hump       The detector.
 * @param[in]     pitch_deg    Pitch now (+ = nose up).
 * @param[in]     distance_mm  Distance driven now.
 *
 * @return A packed result with .f.valid = 1 when a hump has just ended.
 */
packed_hump_result_t
hump_update (hump_detector_t * p_hump, float32_t pitch_deg,
             float32_t distance_mm)
{
    packed_hump_result_t result  = { .raw = 0u };
    float32_t            step_mm = p_hump->have_last
                                   ? (distance_mm - p_hump->last_dist) : 0.0f;
    float32_t            tilt    = fabsf(pitch_deg);
    bool                 b_level = (tilt < p_hump->end_deg);

    p_hump->last_dist = distance_mm;
    p_hump->have_last = true;

    if ((!p_hump->active) && (tilt >= p_hump->start_deg))
    {
        p_hump->active     = true;
        p_hump->height_mm  = 0.0f;
        p_hump->peak_mm    = 0.0f;
        p_hump->max_pitch  = 0.0f;
        p_hump->flat_mm    = 0.0f;
        p_hump->max_up     = 0.0f;
        p_hump->max_down   = 0.0f;
        p_hump->start_dist = distance_mm - step_mm;
    }

    if (p_hump->active)
    {
        p_hump->height_mm += sinf(pitch_deg * DEG2RAD) * step_mm;
        p_hump->peak_mm    = fmaxf(p_hump->peak_mm, p_hump->height_mm);
        p_hump->max_pitch  = fmaxf(p_hump->max_pitch, tilt);
        p_hump->max_up     = fmaxf(p_hump->max_up, pitch_deg);
        p_hump->max_down   = fmaxf(p_hump->max_down, -pitch_deg);

        if (b_level)
        {
            p_hump->flat_mm += fabsf(step_mm);
        }
        else
        {
            p_hump->flat_mm = 0.0f;
        }
    }

    if ((p_hump->active) && b_level
        && (p_hump->flat_mm >= p_hump->settle_mm))
    {
        p_hump->active = false;

        /* A one-sided tilt is an acceleration, not a hump. */
        if ((p_hump->max_up >= p_hump->start_deg)
            && (p_hump->max_down >= p_hump->start_deg))
        {
            float32_t length = fabsf(distance_mm - p_hump->start_dist)
                               - p_hump->flat_mm;

            /* Casts: rounded peak, clamped to the 8-bit field. */
            result.f.peak_mm    = (uint32_t) packed_clamp_i32(
                (int32_t) (p_hump->peak_mm + ROUND_HALF), 0, BYTE_MAX);
            /* Casts: rounded length in 4 mm units, clamped to 8 bits. */
            result.f.length_4mm = (uint32_t) packed_clamp_i32(
                (int32_t) ((length / LENGTH_UNIT_MM) + ROUND_HALF), 0,
                BYTE_MAX);
            /* Casts: rounded pitch, clamped to the 6-bit field. */
            result.f.max_pitch  = (uint32_t) packed_clamp_i32(
                (int32_t) (p_hump->max_pitch + ROUND_HALF), 0, PITCH_MAX);
            result.f.valid      = 1u;
        }
    }

    return (result);
}

/*** end of file ***/
