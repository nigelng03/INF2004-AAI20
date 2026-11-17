/** @file obstacle_profile.c
 *
 * @brief Finds the obstacle in the car's path in a scan, places its edges
 * between the last angle that saw it and the next one out (minus any beam
 * spread), and measures its width, the clearance on each side and the
 * bypass side.
 */

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include "obstacle_profile.h"

#define DEG2RAD        0.017453292f
#define ROUND_HALF     0.5f
#define HALF           0.5f
#define EDGE_OFFSET    45       /* Angle -45..45 -> index 0..18.  */
#define EDGE_STEP      5.0f
#define EDGE_MAX       18
#define CM_FIELD_MAX   127      /* 7-bit distance / width fields. */
#define NO_INDEX       (-1)

static bool     obstacle_profile_in_range(uint16_t distance_cm,
                                          uint16_t max_range_cm);
static uint16_t obstacle_profile_diff(uint16_t first, uint16_t second);
static bool     obstacle_profile_same(obstacle_profile_point_t const * p_from,
                                      obstacle_profile_point_t const * p_to,
                                      uint16_t nearest_cm,
                                      obstacle_profile_config_t const * p_cfg);
static int32_t  obstacle_profile_round(float32_t value);
static void     obstacle_profile_sort(obstacle_profile_point_t * p_points,
                                      uint8_t count);
static int32_t  obstacle_profile_nearest(
                    obstacle_profile_point_t const * p_points, uint8_t count,
                    obstacle_profile_config_t const * p_cfg);
static float32_t obstacle_profile_clear(
                    obstacle_profile_point_t const * p_points, uint8_t count,
                    int32_t first, int32_t last, float32_t edge_cm,
                    float32_t limit_cm, float32_t side,
                    obstacle_profile_config_t const * p_cfg);
static uint32_t obstacle_profile_edge_index(float32_t angle_deg);

/*!
 * @brief Profile the obstacle in the car's path.
 *
 * @param[in,out] p_points  Scan readings (sorted here by angle).
 * @param[in]     count     Number of readings.
 * @param[in]     p_config  The settings.
 * @param[out]    p_detail  Extents, clearances, echo edges; may be NULL.
 *
 * @return The profile; .f.valid = 0 if nothing is in the car's path.
 */
packed_obstacle_profile_t
obstacle_profile_build (obstacle_profile_point_t * p_points, uint8_t count,
                        obstacle_profile_config_t const * p_config,
                        obstacle_profile_detail_t * p_detail)
{
    packed_obstacle_profile_t result = { .raw = 0u };
    int32_t                   nearest;

    obstacle_profile_sort(p_points, count);
    nearest = obstacle_profile_nearest(p_points, count, p_config);

    if (NO_INDEX != nearest)
    {
        uint16_t  nearest_cm = p_points[nearest].distance_cm;
        int32_t   low        = nearest;
        int32_t   high       = nearest;
        float32_t low_deg;
        float32_t high_deg;
        float32_t mid_deg;
        float32_t left_deg;
        float32_t right_deg;
        float32_t left_cm;
        float32_t right_cm;
        float32_t left_clear;
        float32_t right_clear;
        float32_t limit_cm;
        bool      b_left_blocked;
        bool      b_right_blocked;

        /* Grow the cluster while neighbours look like the same object. */
        while ((low > 0)
               && (obstacle_profile_same(&p_points[low], &p_points[low - 1],
                                         nearest_cm, p_config)))
        {
            low--;
        }

        while ((high < (count - 1))
               && (obstacle_profile_same(&p_points[high], &p_points[high + 1],
                                         nearest_cm, p_config)))
        {
            high++;
        }

        /* Each edge lies between the last angle that saw the obstacle and
         * the next angle out (if any); then move it inwards by the beam
         * spread (not past the middle).
         */
        low_deg   = p_points[low].angle_deg;
        high_deg  = p_points[high].angle_deg;
        mid_deg   = HALF * (low_deg + high_deg);
        low_deg   = (low > 0) ? (HALF * (low_deg + p_points[low - 1].angle_deg))
                              : low_deg;
        high_deg  = (high < (count - 1))
                    ? (HALF * (high_deg + p_points[high + 1].angle_deg))
                    : high_deg;
        left_deg  = fmaxf(high_deg - p_config->beam_half_deg, mid_deg);
        right_deg = fminf(low_deg + p_config->beam_half_deg, mid_deg);
        left_cm   = p_points[high].distance_cm * sinf(left_deg * DEG2RAD);
        right_cm  = p_points[low].distance_cm * sinf(right_deg * DEG2RAD);

        /* Cast: a distance in cm (0..511) is exact as a float. */
        limit_cm    = (float32_t) nearest_cm + p_config->zone_cm;
        left_clear  = obstacle_profile_clear(p_points, count, high + 1,
                                             count - 1, left_cm, limit_cm,
                                             1.0f, p_config);
        right_clear = obstacle_profile_clear(p_points, count, 0, low - 1,
                                             right_cm, limit_cm, -1.0f,
                                             p_config);
        /* Reaching the end of the scan: what is beyond is unknown. */
        left_clear      = (high == (count - 1)) ? 0.0f : left_clear;
        right_clear     = (0 == low) ? 0.0f : right_clear;
        b_left_blocked  = (left_clear < p_config->need_cm);
        b_right_blocked = (right_clear < p_config->need_cm);

        /* Cast: clamped to the 7-bit field first. */
        result.f.distance_cm   = (uint32_t) packed_clamp_i32(nearest_cm, 0,
                                                             CM_FIELD_MAX);
        /* Cast: clamped to the 7-bit field first. */
        result.f.width_cm      = (uint32_t) packed_clamp_i32(
            obstacle_profile_round(left_cm - right_cm), 0, CM_FIELD_MAX);
        result.f.left_edge     = obstacle_profile_edge_index(left_deg);
        result.f.right_edge    = obstacle_profile_edge_index(right_deg);
        result.f.left_blocked  = b_left_blocked ? 1u : 0u;
        result.f.right_blocked = b_right_blocked ? 1u : 0u;

        if (b_left_blocked != b_right_blocked)
        {
            result.f.side_left = b_right_blocked ? 1u : 0u;
        }
        else
        {
            /* Both free: the side that needs the smaller sideways move
             * (the write-up: minimise deviation from the route).
             */
            result.f.side_left = (left_cm <= -right_cm) ? 1u : 0u;
        }

        result.f.valid = 1u;

        if (NULL != p_detail)
        {
            /* Cast: a sideways offset within a 1 m scan fits int16_t. */
            p_detail->left_extent_cm  = (int16_t) obstacle_profile_round(
                left_cm);
            /* Cast: as above. */
            p_detail->right_extent_cm = (int16_t) obstacle_profile_round(
                right_cm);
            /* Cast: a gap of 0..255 cm (255 = open) fits int16_t. */
            p_detail->left_clear_cm   = (int16_t) obstacle_profile_round(
                left_clear);
            /* Cast: as above. */
            p_detail->right_clear_cm  = (int16_t) obstacle_profile_round(
                right_clear);
            p_detail->echo_left_deg   = p_points[high].angle_deg;
            p_detail->echo_right_deg  = p_points[low].angle_deg;
            p_detail->b_left_unseen   = (high == (count - 1));
            p_detail->b_right_unseen  = (0 == low);
        }
    }

    return (result);
}

/*!
 * @brief Sort a scan by angle, right (-) to left (+) (insertion sort).
 *
 * @param[in,out] p_points  The scan.
 * @param[in]     count     Number of readings.
 */
static void
obstacle_profile_sort (obstacle_profile_point_t * p_points, uint8_t count)
{
    for (uint32_t index = 1u; index < count; index++)
    {
        obstacle_profile_point_t key  = p_points[index];
        uint32_t                 slot = index;

        while ((slot > 0u) && (p_points[slot - 1u].angle_deg > key.angle_deg))
        {
            p_points[slot] = p_points[slot - 1u];
            slot--;
        }

        p_points[slot] = key;
    }
}

/*!
 * @brief Index of the nearest echo within +-path_deg of straight ahead.
 *
 * @param[in] p_points  The scan.
 * @param[in] count     Number of readings.
 * @param[in] p_cfg     The settings.
 *
 * @return The index, or NO_INDEX if nothing is in the car's path.
 */
static int32_t
obstacle_profile_nearest (obstacle_profile_point_t const * p_points,
                          uint8_t count,
                          obstacle_profile_config_t const * p_cfg)
{
    int32_t nearest = NO_INDEX;

    for (int32_t index = 0; index < count; index++)
    {
        int32_t angle   = p_points[index].angle_deg;
        bool    b_ahead = (angle <= p_cfg->path_deg)
                          && (angle >= -p_cfg->path_deg);

        if ((b_ahead)
            && (obstacle_profile_in_range(p_points[index].distance_cm,
                                          p_cfg->max_range_cm))
            && ((NO_INDEX == nearest)
                || (p_points[index].distance_cm
                    < p_points[nearest].distance_cm)))
        {
            nearest = index;
        }
    }

    return (nearest);
}

/*!
 * @brief Sideways gap beside one edge of the obstacle.
 *
 * @param[in] p_points  The sorted scan.
 * @param[in] count     Number of readings.
 * @param[in] first     First index on this side (may be past the end).
 * @param[in] last      Last index on this side (may be before the start).
 * @param[in] edge_cm   Sideways position of the obstacle's edge.
 * @param[in] limit_cm  Echoes farther ahead than this do not count.
 * @param[in] side      +1 for the left side, -1 for the right.
 * @param[in] p_cfg     The settings.
 *
 * @return The gap in cm, or OBSTACLE_OPEN_CM if nothing limits it.
 */
static float32_t
obstacle_profile_clear (obstacle_profile_point_t const * p_points,
                        uint8_t count, int32_t first, int32_t last,
                        float32_t edge_cm, float32_t limit_cm, float32_t side,
                        obstacle_profile_config_t const * p_cfg)
{
    float32_t gap = OBSTACLE_OPEN_CM;

    for (int32_t index = first; (index <= last) && (index < count); index++)
    {
        float32_t distance = p_points[index].distance_cm;
        float32_t radians  = p_points[index].angle_deg * DEG2RAD;

        if ((index >= 0)
            && (obstacle_profile_in_range(p_points[index].distance_cm,
                                          p_cfg->max_range_cm))
            && ((distance * cosf(radians)) <= limit_cm))
        {
            gap = fminf(gap, fmaxf(0.0f, side * ((distance * sinf(radians))
                                                 - edge_cm)));
        }
    }

    return (gap);
}

/*!
 * @brief Packed edge index for an angle (5-degree steps).
 *
 * @param[in] angle_deg  -45..45.
 *
 * @return 0..18.
 */
static uint32_t
obstacle_profile_edge_index (float32_t angle_deg)
{
    /* Cast: clamped to 0..18 first. */
    return ((uint32_t) packed_clamp_i32(
        obstacle_profile_round((angle_deg + EDGE_OFFSET) / EDGE_STEP), 0,
        EDGE_MAX));
}

/*!
 * @brief Is a reading an echo within range?
 *
 * @param[in] distance_cm   The reading.
 * @param[in] max_range_cm  Farthest distance that counts.
 *
 * @return true if it is an echo within range.
 */
static bool
obstacle_profile_in_range (uint16_t distance_cm, uint16_t max_range_cm)
{
    return ((DISTANCE_NONE_CM != distance_cm)
            && (distance_cm <= max_range_cm));
}

/*!
 * @brief Absolute difference of two distances.
 *
 * @param[in] first   One distance.
 * @param[in] second  The other distance.
 *
 * @return |first - second|.
 */
static uint16_t
obstacle_profile_diff (uint16_t first, uint16_t second)
{
    /* Casts: the difference of two uint16_t values, larger minus smaller,
     * fits uint16_t.
     */
    return ((first > second) ? (uint16_t) (first - second)
                             : (uint16_t) (second - first));
}

/*!
 * @brief Does a neighbouring reading belong to the same object?
 *
 * @param[in] p_from      The reading already in the cluster.
 * @param[in] p_to        Its neighbour.
 * @param[in] nearest_cm  The cluster's nearest distance.
 * @param[in] p_cfg       The settings.
 *
 * @return true if the neighbour joins the cluster.
 */
static bool
obstacle_profile_same (obstacle_profile_point_t const * p_from,
                       obstacle_profile_point_t const * p_to,
                       uint16_t nearest_cm,
                       obstacle_profile_config_t const * p_cfg)
{
    return ((obstacle_profile_in_range(p_to->distance_cm, p_cfg->max_range_cm))
            && (p_to->distance_cm <= (nearest_cm + p_cfg->depth_tol_cm))
            && (obstacle_profile_diff(p_to->distance_cm, p_from->distance_cm)
                <= p_cfg->jump_cm));
}

/*!
 * @brief Round half away from zero to a whole number.
 *
 * @param[in] value  The value.
 *
 * @return The rounded value.
 */
static int32_t
obstacle_profile_round (float32_t value)
{
    float32_t half = (value >= 0.0f) ? ROUND_HALF : -ROUND_HALF;

    /* Cast: truncation after adding +-0.5 rounds half away from zero. */
    return ((int32_t) (value + half));
}

/*** end of file ***/
