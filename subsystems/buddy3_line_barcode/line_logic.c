/** @file line_logic.c
 *
 * @brief Straddle-mode steering, crossings, junctions and off-track logic.
 */

#include <math.h>
#include <stddef.h>
#include "line_logic.h"
#include "config.h"

#define MIN_CONTRAST   300u     /* 12-bit counts (~7 % of full scale). */
#define ADC_FULL_SCALE 4095u
#define QUANT_LEVELS   15.0f    /* 0..1 -> 0..15.                      */
#define QUANT_MAX      15
#define ROUND_HALF     0.5f
#define SIDE_LEFT      1
#define SIDE_RIGHT     (-1)

static float32_t line_logic_blackness(line_logic_calib_t const * p_cal,
                                      uint32_t sensor, uint16_t raw);
static uint32_t  line_logic_quantise(float32_t blackness);
static void      line_logic_on_black(line_logic_t * p_logic,
                                     float32_t distance_mm);
static void      line_logic_on_white(line_logic_t * p_logic,
                                     float32_t distance_mm);
static float32_t line_logic_steer(line_logic_t * p_logic, float32_t edge,
                                  float32_t center, uint32_t now_ms,
                                  bool * p_b_lost);
static void      line_logic_track_dark(line_logic_t * p_logic,
                                       float32_t edge, float32_t center,
                                       float32_t outer, uint32_t now_ms);

/*!
 * @brief Start a calibration: forget the previous extremes.
 *
 * @param[out] p_cal  The calibration to fill.
 */
void
line_logic_calib_begin (line_logic_calib_t * p_cal)
{
    for (uint32_t sensor = 0u; sensor < LINE_LOGIC_SENSORS; sensor++)
    {
        p_cal->lo[sensor] = ADC_FULL_SCALE;
        p_cal->hi[sensor] = 0u;
    }

    p_cal->calibrated = false;
    p_cal->outer_ok   = false;
}

/*!
 * @brief Feed one set of raw readings while the car is slid over the line.
 *
 * @param[in,out] p_cal  The calibration being built.
 * @param[in]     p_raw  LINE_LOGIC_SENSORS raw ADC values.
 */
void
line_logic_calib_feed (line_logic_calib_t * p_cal, uint16_t const * p_raw)
{
    for (uint32_t sensor = 0u; sensor < LINE_LOGIC_SENSORS; sensor++)
    {
        if (p_raw[sensor] < p_cal->lo[sensor])
        {
            p_cal->lo[sensor] = p_raw[sensor];
        }

        if (p_raw[sensor] > p_cal->hi[sensor])
        {
            p_cal->hi[sensor] = p_raw[sensor];
        }
    }
}

/*!
 * @brief Finish a calibration: both line sensors need enough contrast.
 *
 * @param[in,out] p_cal  The calibration.
 *
 * @return false if there was not enough contrast.
 */
bool
line_logic_calib_finish (line_logic_calib_t * p_cal)
{
    bool b_ok = (p_cal->hi[LINE_LOGIC_EDGE]
                 > (p_cal->lo[LINE_LOGIC_EDGE] + MIN_CONTRAST))
                && (p_cal->hi[LINE_LOGIC_CENTER]
                    > (p_cal->lo[LINE_LOGIC_CENTER] + MIN_CONTRAST));

    p_cal->outer_ok   = (p_cal->hi[LINE_LOGIC_OUTER]
                         > (p_cal->lo[LINE_LOGIC_OUTER] + MIN_CONTRAST));
    p_cal->calibrated = b_ok;

    return (b_ok);
}

/*!
 * @brief Start the logic with a calibration.
 *
 * @param[out] p_logic  The logic state.
 * @param[in]  p_cal    The calibration to use.
 * @param[in]  now_ms   Current time.
 */
void
line_logic_init (line_logic_t * p_logic, line_logic_calib_t const * p_cal,
                 uint32_t now_ms)
{
    p_logic->cal              = *p_cal;
    p_logic->black_active     = false;
    p_logic->white_active     = false;
    p_logic->latched          = false;
    p_logic->junction_pending = false;
    p_logic->black_from_mm    = 0.0f;
    p_logic->white_from_mm    = 0.0f;
    p_logic->seq              = 0u;
    line_logic_reset(p_logic, now_ms);
}

/*!
 * @brief Forget the steering history (after a crossing, turn or restart).
 *
 * @param[out] p_logic  The logic state.
 * @param[in]  now_ms   Current time.
 */
void
line_logic_reset (line_logic_t * p_logic, uint32_t now_ms)
{
    p_logic->last_seen_ms  = now_ms;
    p_logic->dark          = false;
    p_logic->dark_since_ms = now_ms;
    p_logic->last_side     = SIDE_LEFT;
}

/*!
 * @brief One update from raw readings.
 *
 * @param[in,out] p_logic      The logic state.
 * @param[in]     p_raw        LINE_LOGIC_SENSORS raw ADC values.
 * @param[in]     now_ms       Current time.
 * @param[in]     distance_mm  Distance driven (for junction confirmation).
 * @param[out]    p_error_out  Full-resolution steering error -1..+1
 *                             (+ = line to the LEFT); may be NULL.
 *
 * @return The packed status (the same error quantised to 5 bits).
 */
packed_line_status_t
line_logic_update (line_logic_t * p_logic, uint16_t const * p_raw,
                   uint32_t now_ms, float32_t distance_mm,
                   float32_t * p_error_out)
{
    packed_line_status_t status = { .raw = 0u };
    float32_t edge   = line_logic_blackness(&p_logic->cal, LINE_LOGIC_EDGE,
                                            p_raw[LINE_LOGIC_EDGE]);
    float32_t center = line_logic_blackness(&p_logic->cal, LINE_LOGIC_CENTER,
                                            p_raw[LINE_LOGIC_CENTER]);
    float32_t outer  = line_logic_blackness(&p_logic->cal, LINE_LOGIC_OUTER,
                                            p_raw[LINE_LOGIC_OUTER]);
    bool      b_lost = false;
    float32_t error  = line_logic_steer(p_logic, edge, center, now_ms,
                                        &b_lost);
    float32_t rounding;
    bool      b_crossing;

    /* Crossing / junction: the line sensors (~24 mm apart on an 18 mm line)
     * can only both be black when crossing another line.
     */
    b_crossing = (edge >= LINE_SEEN) && (center >= LINE_SEEN);

    if (b_crossing)
    {
        line_logic_on_black(p_logic, distance_mm);
    }
    else
    {
        line_logic_on_white(p_logic, distance_mm);
    }

    line_logic_track_dark(p_logic, edge, center, outer, now_ms);
    rounding          = (error >= 0.0f) ? ROUND_HALF : -ROUND_HALF;
    status.f.edge     = line_logic_quantise(edge);
    status.f.center   = line_logic_quantise(center);
    status.f.outer    = line_logic_quantise(outer);
    /* Cast: the rounded error is -15..+15 after the clamp. */
    status.f.error    = packed_to_field(packed_clamp_i32(
        (int32_t) ((error * QUANT_LEVELS) + rounding), -QUANT_MAX, QUANT_MAX),
        LINE_ERROR_BITS);
    status.f.lost     = b_lost;
    status.f.last_side = (p_logic->last_side > 0);
    status.f.crossing = b_crossing;
    status.f.junction = p_logic->junction_pending;
    p_logic->junction_pending = false;              /* One-shot. */
    status.f.dark      = p_logic->dark;
    status.f.off_track = (p_logic->dark)
                         && ((now_ms - p_logic->dark_since_ms)
                             >= OFF_TRACK_MS);
    status.f.calibrated = p_logic->cal.calibrated;
    status.f.seq        = p_logic->seq;
    p_logic->seq++;

    if (NULL != p_error_out)
    {
        *p_error_out = error;
    }

    return (status);
}

/*!
 * @brief Straddle steering: the line sits between centre and edge sensor.
 *
 * @param[in,out] p_logic  The logic state (last seen time, last side).
 * @param[in]     edge     Edge sensor blackness 0..1.
 * @param[in]     center   Centre sensor blackness 0..1.
 * @param[in]     now_ms   Current time.
 * @param[out]    p_b_lost Set true if the line has been unseen too long.
 *
 * @return The steering error -1..+1 (+ = line to the left), 0 if unseen.
 */
static float32_t
line_logic_steer (line_logic_t * p_logic, float32_t edge, float32_t center,
                  uint32_t now_ms, bool * p_b_lost)
{
    /* Converts "toward the edge sensor" into "+ = line to the left". */
    float32_t side  = (0 != LINE_EDGE_ON_RIGHT) ? -1.0f : 1.0f;
    float32_t error = 0.0f;

    if ((edge >= LINE_GLIMPSE) || (center >= LINE_GLIMPSE))
    {
        p_logic->last_seen_ms = now_ms;
    }

    if ((edge >= LINE_SEEN) || (center >= LINE_SEEN))
    {
        /* + = the line is under the edge sensor. */
        float32_t diff = fmaxf(fminf((edge - center) * STRADDLE_GAIN, 1.0f),
                               -1.0f);

        error = side * diff;
        p_logic->last_side = ((side * ((diff >= 0.0f) ? 1.0f : -1.0f)) > 0.0f)
                             ? SIDE_LEFT : SIDE_RIGHT;
    }
    else if ((now_ms - p_logic->last_seen_ms) > STRADDLE_BLIND_MS)
    {
        *p_b_lost = true;  /* Both white too long: centred and lost alike. */
    }
    else
    {
        /* Briefly blind between the sensors. */
    }

    return (error);
}

/*!
 * @brief Off track: every sensor dark (no surface close enough to reflect).
 *
 * @param[in,out] p_logic  The logic state (dark flag and start time).
 * @param[in]     edge     Edge sensor blackness 0..1.
 * @param[in]     center   Centre sensor blackness 0..1.
 * @param[in]     outer    Outer sensor blackness 0..1.
 * @param[in]     now_ms   Current time.
 */
static void
line_logic_track_dark (line_logic_t * p_logic, float32_t edge,
                       float32_t center, float32_t outer, uint32_t now_ms)
{
    bool b_dark = (edge >= OFF_TRACK_LEVEL) && (center >= OFF_TRACK_LEVEL)
                  && ((!p_logic->cal.outer_ok) || (outer >= OFF_TRACK_LEVEL));

    if (!b_dark)
    {
        p_logic->dark = false;
    }
    else if (!p_logic->dark)
    {
        p_logic->dark          = true;
        p_logic->dark_since_ms = now_ms;
    }
    else
    {
        /* Still dark: keep the start time. */
    }
}

/*!
 * @brief Calibrated blackness of one sensor.
 *
 * @param[in] p_cal   The calibration.
 * @param[in] sensor  Sensor index.
 * @param[in] raw     Raw ADC value.
 *
 * @return 0 (white) .. 1 (black).
 */
static float32_t
line_logic_blackness (line_logic_calib_t const * p_cal, uint32_t sensor,
                      uint16_t raw)
{
    int32_t   span   = ((int32_t) p_cal->hi[sensor])     /* Cast: 12-bit. */
                       - ((int32_t) p_cal->lo[sensor]);  /* Cast: 12-bit. */
    float32_t offset = ((int32_t) raw)                   /* Cast: 12-bit. */
                       - ((int32_t) p_cal->lo[sensor]);  /* Cast: 12-bit. */
    float32_t value;

    if (span < 1)
    {
        span = 1;
    }

    value = offset / span;

    if (value < 0.0f)
    {
        value = 0.0f;
    }

    if (value > 1.0f)
    {
        value = 1.0f;
    }

    return ((0 != LINE_BLACK_IS_HIGH) ? value : (1.0f - value));
}

/*!
 * @brief Quantise a 0..1 blackness to 0..15 (4 bits).
 *
 * @param[in] blackness  0..1.
 *
 * @return 0..15.
 */
static uint32_t
line_logic_quantise (float32_t blackness)
{
    /* Casts: 0..15 after the clamp, so it fits both types. */
    return ((uint32_t) packed_clamp_i32(
        (int32_t) ((blackness * QUANT_LEVELS) + ROUND_HALF), 0, QUANT_MAX));
}

/*!
 * @brief Both line sensors black: time the crossing, confirm a junction.
 *
 * @param[in,out] p_logic      The logic state.
 * @param[in]     distance_mm  Distance driven.
 */
static void
line_logic_on_black (line_logic_t * p_logic, float32_t distance_mm)
{
    p_logic->white_active = false;

    if (!p_logic->black_active)
    {
        p_logic->black_active  = true;
        p_logic->black_from_mm = distance_mm;
    }

    if ((!p_logic->latched)
        && ((distance_mm - p_logic->black_from_mm) >= JUNCTION_CONFIRM_MM))
    {
        p_logic->latched          = true;
        p_logic->junction_pending = true;
    }
}

/*!
 * @brief Not both black: unlatch the junction once clear for a distance.
 *
 * @param[in,out] p_logic      The logic state.
 * @param[in]     distance_mm  Distance driven.
 */
static void
line_logic_on_white (line_logic_t * p_logic, float32_t distance_mm)
{
    p_logic->black_active = false;

    if (p_logic->latched)
    {
        if (!p_logic->white_active)
        {
            p_logic->white_active  = true;
            p_logic->white_from_mm = distance_mm;
        }
        else if ((distance_mm - p_logic->white_from_mm) >= JUNCTION_CLEAR_MM)
        {
            p_logic->latched = false;
        }
        else
        {
            /* Not clear for long enough yet. */
        }
    }
}

/*** end of file ***/
