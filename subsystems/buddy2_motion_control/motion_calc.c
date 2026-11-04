/** @file motion_calc.c
 *
 * @brief Self-calibration maths: mm per count and track width.
 */

#include "motion_calc.h"

#define PI_F         3.14159265f
#define MM_PER_CM    10.0f
#define HALF_DIVISOR 2.0f

/*!
 * @brief Distance per encoder count from a straight wall approach.
 *
 * @param[in] start_cm       Wall distance before driving.
 * @param[in] end_cm         Wall distance after driving.
 * @param[in] counts         Encoder counts driven (average of both wheels).
 * @param[in] min_travel_cm  Smallest travel that gives a usable result.
 *
 * @return mm per count, or 0 if the travel or the counts are too small.
 */
float32_t
motion_calc_mm_per_count (float32_t start_cm, float32_t end_cm,
                          float32_t counts, float32_t min_travel_cm)
{
    float32_t travel_cm = start_cm - end_cm;
    float32_t result    = 0.0f;

    if ((counts > 0.0f) && (travel_cm >= min_travel_cm))
    {
        result = (travel_cm * MM_PER_CM) / counts;
    }

    return (result);
}

/*!
 * @brief Reset a black-run tracker.
 *
 * @param[out] p_tracker  The tracker.
 */
void
motion_calc_tracker_init (motion_calc_tracker_t * p_tracker)
{
    p_tracker->in_run    = false;
    p_tracker->run_len   = 0u;
    p_tracker->run_start = 0.0f;
    p_tracker->run_end   = 0.0f;
    p_tracker->found     = 0u;

    for (uint32_t index = 0u; index < MOTION_CALC_RUNS; index++)
    {
        p_tracker->mids[index] = 0.0f;
    }
}

/*!
 * @brief Feed one sample; a run of min_run black samples counts as a run.
 *
 * @param[in,out] p_tracker  The tracker.
 * @param[in]     count      Wheel counts turned so far.
 * @param[in]     b_black    The sensor sees the line now.
 * @param[in]     min_run    Shortest run (in samples) that counts.
 *
 * @return The number of complete runs found so far (at most 2).
 */
uint8_t
motion_calc_tracker_add (motion_calc_tracker_t * p_tracker, float32_t count,
                         bool b_black, uint16_t min_run)
{
    if (p_tracker->found < MOTION_CALC_RUNS)
    {
        if (b_black)
        {
            if (!p_tracker->in_run)
            {
                p_tracker->in_run    = true;
                p_tracker->run_len   = 0u;
                p_tracker->run_start = count;
            }

            p_tracker->run_len++;
            p_tracker->run_end = count;
        }
        else if (p_tracker->in_run)
        {
            p_tracker->in_run = false;

            if (p_tracker->run_len >= min_run)
            {
                p_tracker->mids[p_tracker->found] =
                    (p_tracker->run_start + p_tracker->run_end)
                    / HALF_DIVISOR;
                p_tracker->found++;
            }
        }
        else
        {
            /* White and no run in progress: nothing to do. */
        }
    }

    return (p_tracker->found);
}

/*!
 * @brief Track width from a 180-degree spin: each wheel moves pi * W / 2.
 *
 * @param[in] counts_for_180  Counts between the two line sightings.
 * @param[in] mm_per_count    Distance per count.
 *
 * @return The track width in mm.
 */
float32_t
motion_calc_track_width (float32_t counts_for_180, float32_t mm_per_count)
{
    return ((HALF_DIVISOR * counts_for_180 * mm_per_count) / PI_F);
}

/*** end of file ***/
