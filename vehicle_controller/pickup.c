/** @file pickup.c
 *
 * @brief Pick-up detection from the IR sensors (no surface) and the IMU
 * tilt. See pickup.h.
 */

#include <math.h>
#include "pickup.h"

/*!
 * @brief Reset the detector.
 *
 * @param[out] p_pickup     The detector.
 * @param[in]  dark_ms      Dark time that means picked up when level or
 *                          tilted beyond tilt_deg.
 * @param[in]  max_dark_ms  Dark time that means picked up at any tilt.
 * @param[in]  tilt_deg     Tilt (pitch or roll) beyond any ramp or hump.
 */
void
pickup_init (pickup_t * p_pickup, uint32_t dark_ms, uint32_t max_dark_ms,
             float32_t tilt_deg)
{
    p_pickup->dark_ms       = dark_ms;
    p_pickup->max_dark_ms   = max_dark_ms;
    p_pickup->tilt_deg      = tilt_deg;
    p_pickup->b_dark        = false;
    p_pickup->dark_since_ms = 0u;
}

/*!
 * @brief Feed one sample.
 *
 * @param[in,out] p_pickup   The detector.
 * @param[in]     b_dark     Every IR sensor dark (no surface) now.
 * @param[in]     b_on_ramp  The IMU says the car is on a hump or ramp.
 * @param[in]     tilt_deg   The larger of |pitch| and |roll| now.
 * @param[in]     now_ms     Time now.
 *
 * @return true if the car has been picked up.
 */
bool
pickup_update (pickup_t * p_pickup, bool b_dark, bool b_on_ramp,
               float32_t tilt_deg, uint32_t now_ms)
{
    bool b_picked = false;

    if (!b_dark)
    {
        p_pickup->b_dark = false;
    }
    else
    {
        uint32_t dark_for;

        if (!p_pickup->b_dark)
        {
            p_pickup->b_dark        = true;
            p_pickup->dark_since_ms = now_ms;
        }

        dark_for = now_ms - p_pickup->dark_since_ms;
        b_picked = (dark_for >= p_pickup->max_dark_ms)
                   || ((dark_for >= p_pickup->dark_ms)
                       && ((!b_on_ramp)
                           || (fabsf(tilt_deg) >= p_pickup->tilt_deg)));
    }

    return (b_picked);
}

/*** end of file ***/
