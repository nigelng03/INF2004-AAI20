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
            result.f.max_tilt   = (uint32_t) packed_clamp_i32(
                (int32_t) (p_hump->max_pitch + ROUND_HALF), 0, PITCH_MAX);
            result.f.valid      = 1u;
        }
    }

    return (result);
}

/*!
 * @brief Height of the lifted wheel for a sideways tilt.
 *
 * @param[in] roll_deg  Roll (either sign).
 * @param[in] track_mm  Distance between the two wheels' contact points.
 *
 * @return Lift in mm (>= 0).
 */
float32_t
hump_lift_mm (float32_t roll_deg, float32_t track_mm)
{
    return (track_mm * tanf(fabsf(roll_deg) * DEG2RAD));
}

/*!
 * @brief Reset the roll averaging.
 *
 * @param[out] p_steady       The filter.
 * @param[in]  length         Samples averaged (1..HUMP_STEADY_MAX).
 * @param[in]  change_length  Samples of |change| averaged for the shake
 *                            (1..HUMP_STEADY_MAX).
 */
void
hump_steady_init (hump_steady_t * p_steady, uint8_t length,
                  uint8_t change_length)
{
    p_steady->length        = ((length >= 1u) && (length <= HUMP_STEADY_MAX))
                              ? length : 1u;
    p_steady->change_length = ((change_length >= 1u)
                               && (change_length <= HUMP_STEADY_MAX))
                              ? change_length : 1u;
    p_steady->count         = 0u;
    p_steady->next          = 0u;
    p_steady->last          = 0.0f;

    for (uint32_t index = 0u; index < HUMP_STEADY_MAX; index++)
    {
        p_steady->window[index] = 0.0f;
        p_steady->change[index] = 0.0f;
    }
}

/*!
 * @brief Add one roll sample.
 *
 * @param[in,out] p_steady     The filter.
 * @param[in]     roll_deg     Roll now.
 * @param[out]    p_shake_deg  Mean |change between samples| over the last
 *                             change_length samples.
 *
 * @return The mean roll over the last length samples.
 */
float32_t
hump_steady_update (hump_steady_t * p_steady, float32_t roll_deg,
                    float32_t * p_shake_deg)
{
    float32_t roll_sum  = 0.0f;
    float32_t shake_sum = 0.0f;
    uint32_t  used;
    uint32_t  changes;

    p_steady->change[p_steady->next] = (0u != p_steady->count)
                                       ? fabsf(roll_deg - p_steady->last)
                                       : 0.0f;
    p_steady->window[p_steady->next] = roll_deg;
    p_steady->last                   = roll_deg;
    /* Cast: the ring index is below HUMP_STEADY_MAX (32). */
    p_steady->next                   = (uint8_t) ((p_steady->next + 1u)
                                                  % HUMP_STEADY_MAX);

    if (p_steady->count < HUMP_STEADY_MAX)
    {
        p_steady->count++;
    }

    used    = (p_steady->count < p_steady->length) ? p_steady->count
                                                   : p_steady->length;
    changes = (p_steady->count < p_steady->change_length)
              ? p_steady->count : p_steady->change_length;

    for (uint32_t back = 1u; back <= used; back++)
    {
        roll_sum += p_steady->window[(p_steady->next + HUMP_STEADY_MAX - back)
                                     % HUMP_STEADY_MAX];
    }

    for (uint32_t back = 1u; back <= changes; back++)
    {
        shake_sum += p_steady->change[(p_steady->next + HUMP_STEADY_MAX
                                       - back) % HUMP_STEADY_MAX];
    }

    *p_shake_deg = shake_sum / changes;

    return (roll_sum / used);
}

/*!
 * @brief Reset a one-wheel detector.
 *
 * @param[out] p_lift       The detector.
 * @param[in]  start_mm     Lift that starts an event.
 * @param[in]  end_mm       Lift below which the car counts as level.
 * @param[in]  settle_ms    Level time that ends an event.
 * @param[in]  min_ms       Events shorter than this (jolts) are dropped.
 * @param[in]  min_peak_mm  Events lower than this are dropped.
 * @param[in]  end_fraction The car also counts as level below this fraction
 *                          of the event's peak (the ground beside a ramp is
 *                          not always level with where the IMU was zeroed).
 */
void
hump_lift_init (hump_lift_t * p_lift, float32_t start_mm, float32_t end_mm,
                uint32_t settle_ms, uint32_t min_ms, float32_t min_peak_mm,
                float32_t end_fraction)
{
    p_lift->start_mm     = start_mm;
    p_lift->end_mm       = end_mm;
    p_lift->settle_ms    = settle_ms;
    p_lift->min_ms       = min_ms;
    p_lift->min_peak_mm  = min_peak_mm;
    p_lift->end_fraction = end_fraction;
    p_lift->active       = false;
    p_lift->armed        = true;
    p_lift->peak_mm      = 0.0f;
    p_lift->max_tilt     = 0.0f;
    p_lift->start_dist   = 0.0f;
    p_lift->start_ms     = 0u;
    p_lift->last_high_ms = 0u;
}

/*!
 * @brief Feed one sample of the one-wheel lift.
 *
 * @param[in,out] p_lift       The detector.
 * @param[in]     lift_mm      Lift now (hump_lift_mm of the filtered roll).
 * @param[in]     tilt_deg     |roll| now, for the report.
 * @param[in]     distance_mm  Distance driven now (for the length only).
 * @param[in]     now_ms       Time now.
 * @param[in]     b_may_start  false while spinning: no new event starts.
 * @param[in]     b_steady     false while the roll is shaky: no new event
 *                             starts and the peak is not raised.
 *
 * @return A packed result with .f.valid = 1 when a ramp has just ended.
 */
packed_hump_result_t
hump_lift_update (hump_lift_t * p_lift, float32_t lift_mm, float32_t tilt_deg,
                  float32_t distance_mm, uint32_t now_ms, bool b_may_start,
                  bool b_steady)
{
    packed_hump_result_t result = { .raw = 0u };

    if ((!p_lift->active) && (lift_mm < p_lift->start_mm))
    {
        p_lift->armed = true;     /* Back down: the next ramp may start. */
    }

    if ((!p_lift->active) && (p_lift->armed) && (b_may_start) && (b_steady)
        && (lift_mm >= p_lift->start_mm))
    {
        p_lift->active       = true;
        p_lift->peak_mm      = 0.0f;
        p_lift->max_tilt     = 0.0f;
        p_lift->start_dist   = distance_mm;
        p_lift->start_ms     = now_ms;
        p_lift->last_high_ms = now_ms;
    }

    if (p_lift->active)
    {
        if (b_steady)
        {
            p_lift->peak_mm  = fmaxf(p_lift->peak_mm, lift_mm);
            p_lift->max_tilt = fmaxf(p_lift->max_tilt, fabsf(tilt_deg));
        }

        if (lift_mm >= fmaxf(p_lift->end_mm,
                             p_lift->end_fraction * p_lift->peak_mm))
        {
            p_lift->last_high_ms = now_ms;
        }
        else if ((now_ms - p_lift->last_high_ms) >= p_lift->settle_ms)
        {
            uint32_t  lifted_ms = p_lift->last_high_ms - p_lift->start_ms;
            float32_t length    = fabsf(distance_mm - p_lift->start_dist);

            p_lift->active = false;
            p_lift->armed  = false;

            if ((lifted_ms >= p_lift->min_ms)
                && (p_lift->peak_mm >= p_lift->min_peak_mm))
            {
                /* Casts: rounded peak, clamped to the 8-bit field. */
                result.f.peak_mm    = (uint32_t) packed_clamp_i32(
                    (int32_t) (p_lift->peak_mm + ROUND_HALF), 0, BYTE_MAX);
                /* Casts: rounded length in 4 mm units, clamped to 8 bits. */
                result.f.length_4mm = (uint32_t) packed_clamp_i32(
                    (int32_t) ((length / LENGTH_UNIT_MM) + ROUND_HALF), 0,
                    BYTE_MAX);
                /* Casts: rounded tilt, clamped to the 6-bit field. */
                result.f.max_tilt   = (uint32_t) packed_clamp_i32(
                    (int32_t) (p_lift->max_tilt + ROUND_HALF), 0, PITCH_MAX);
                result.f.one_wheel  = 1u;
                result.f.valid      = 1u;
            }
        }
        else
        {
            /* Level, but not for long enough yet. */
        }
    }

    return (result);
}

/*** end of file ***/
