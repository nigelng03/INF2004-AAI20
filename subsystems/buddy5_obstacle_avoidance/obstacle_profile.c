/** @file obstacle_profile.c
 *
 * @brief Finds the nearest object in a scan, grows it into a cluster and
 * measures its width, edges and the side with more clearance.
 */

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include "obstacle_profile.h"

#define DEG2RAD        0.017453292f
#define ROUND_HALF     0.5f
#define EDGE_OFFSET    45       /* Angle -45..45 -> index 0..18.  */
#define EDGE_STEP      5
#define EDGE_MAX       18
#define BYTE_MAX       255
#define NO_ECHO_CLEAR  0xFFFFu  /* No echo outside = open space.  */
#define LATERAL_START  1e9f
#define NO_INDEX       (-1)

static bool     obstacle_profile_in_range(uint16_t distance_cm,
                                          uint16_t max_range_cm);
static uint16_t obstacle_profile_diff(uint16_t first, uint16_t second);
static bool     obstacle_profile_same(obstacle_profile_point_t const * p_from,
                                      obstacle_profile_point_t const * p_to,
                                      uint16_t nearest_cm,
                                      uint16_t max_range_cm,
                                      uint16_t depth_tol_cm,
                                      uint16_t jump_cm);
static int32_t  obstacle_profile_round(float32_t value);
static void     obstacle_profile_sort(obstacle_profile_point_t * p_points,
                                      uint8_t count);
static int32_t  obstacle_profile_nearest(
                    obstacle_profile_point_t const * p_points, uint8_t count,
                    uint16_t max_range_cm);
static bool     obstacle_profile_left_wider(
                    obstacle_profile_point_t const * p_points, uint8_t count,
                    int32_t low, int32_t high, uint16_t max_range_cm);

/*!
 * @brief Profile the obstacle in a scan.
 *
 * @param[in,out] p_points           Scan readings (sorted here by angle).
 * @param[in]     count              Number of readings.
 * @param[in]     max_range_cm       Farther readings are ignored.
 * @param[in]     depth_tol_cm       A cluster spans at most this much depth.
 * @param[in]     jump_cm            Larger steps between neighbours split
 *                                   the cluster.
 * @param[out]    p_left_extent_cm   Lateral offset of the left edge
 *                                   (left positive); may be NULL.
 * @param[out]    p_right_extent_cm  Lateral offset of the right edge;
 *                                   may be NULL.
 *
 * @return The profile; .f.valid = 0 if nothing is in range.
 */
packed_obstacle_profile_t
obstacle_profile_build (obstacle_profile_point_t * p_points, uint8_t count,
                        uint16_t max_range_cm, uint16_t depth_tol_cm,
                        uint16_t jump_cm, int16_t * p_left_extent_cm,
                        int16_t * p_right_extent_cm)
{
    packed_obstacle_profile_t result = { .raw = 0u };
    int32_t                   nearest;

    obstacle_profile_sort(p_points, count);
    nearest = obstacle_profile_nearest(p_points, count, max_range_cm);

    if (NO_INDEX != nearest)
    {
        uint16_t  nearest_cm = p_points[nearest].distance_cm;
        int32_t   low        = nearest;
        int32_t   high       = nearest;
        float32_t lat_min    = LATERAL_START;
        float32_t lat_max    = -LATERAL_START;

        /* Grow the cluster while neighbours look like the same object. */
        while ((low > 0)
               && (obstacle_profile_same(&p_points[low], &p_points[low - 1],
                                         nearest_cm, max_range_cm,
                                         depth_tol_cm, jump_cm)))
        {
            low--;
        }

        while ((high < (count - 1))
               && (obstacle_profile_same(&p_points[high], &p_points[high + 1],
                                         nearest_cm, max_range_cm,
                                         depth_tol_cm, jump_cm)))
        {
            high++;
        }

        for (int32_t index = low; index <= high; index++)
        {
            float32_t distance = p_points[index].distance_cm;
            float32_t angle    = p_points[index].angle_deg;
            float32_t lateral  = distance * sinf(angle * DEG2RAD);

            lat_min = fminf(lat_min, lateral);
            lat_max = fmaxf(lat_max, lateral);
        }

        /* Cast: clamped to 0..255 first. */
        result.f.distance_cm = (uint32_t) packed_clamp_i32(nearest_cm, 0,
                                                           BYTE_MAX);
        /* Cast: clamped to 0..255 first. */
        result.f.width_cm    = (uint32_t) packed_clamp_i32(
            obstacle_profile_round(lat_max - lat_min), 0, BYTE_MAX);
        /* Cast: clamped to 0..18 first. */
        result.f.right_edge  = (uint32_t) packed_clamp_i32(
            (p_points[low].angle_deg + EDGE_OFFSET) / EDGE_STEP, 0,
            EDGE_MAX);
        /* Cast: clamped to 0..18 first. */
        result.f.left_edge   = (uint32_t) packed_clamp_i32(
            (p_points[high].angle_deg + EDGE_OFFSET) / EDGE_STEP, 0,
            EDGE_MAX);
        result.f.side_left   = obstacle_profile_left_wider(
            p_points, count, low, high, max_range_cm);
        result.f.valid       = 1u;

        if (NULL != p_left_extent_cm)
        {
            /* Cast: a lateral offset within a 100 cm scan fits int16_t. */
            *p_left_extent_cm = (int16_t) obstacle_profile_round(lat_max);
        }

        if (NULL != p_right_extent_cm)
        {
            /* Cast: a lateral offset within a 100 cm scan fits int16_t. */
            *p_right_extent_cm = (int16_t) obstacle_profile_round(lat_min);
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
 * @brief Index of the nearest echo within range.
 *
 * @param[in] p_points      The scan.
 * @param[in] count         Number of readings.
 * @param[in] max_range_cm  Farthest distance that counts.
 *
 * @return The index, or NO_INDEX if nothing is in range.
 */
static int32_t
obstacle_profile_nearest (obstacle_profile_point_t const * p_points,
                          uint8_t count, uint16_t max_range_cm)
{
    int32_t nearest = NO_INDEX;

    for (int32_t index = 0; index < count; index++)
    {
        if ((obstacle_profile_in_range(p_points[index].distance_cm,
                                       max_range_cm))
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
 * @brief Does the left side have at least as much clearance as the right?
 *
 * Clearance beyond each edge is the nearest echo outside the cluster
 * (no echo = open space).
 *
 * @param[in] p_points      The sorted scan.
 * @param[in] count         Number of readings.
 * @param[in] low           First index of the cluster (right edge).
 * @param[in] high          Last index of the cluster (left edge).
 * @param[in] max_range_cm  Farthest distance that counts.
 *
 * @return true to bypass on the left.
 */
static bool
obstacle_profile_left_wider (obstacle_profile_point_t const * p_points,
                             uint8_t count, int32_t low, int32_t high,
                             uint16_t max_range_cm)
{
    uint16_t right_clear = NO_ECHO_CLEAR;
    uint16_t left_clear  = NO_ECHO_CLEAR;

    for (int32_t index = 0; index < count; index++)
    {
        uint16_t distance = p_points[index].distance_cm;
        bool     b_echo   = obstacle_profile_in_range(distance, max_range_cm);

        if (b_echo && (index < low) && (distance < right_clear))
        {
            right_clear = distance;
        }

        if (b_echo && (index > high) && (distance < left_clear))
        {
            left_clear = distance;
        }
    }

    return (left_clear >= right_clear);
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
 * @param[in] p_from        The reading already in the cluster.
 * @param[in] p_to          Its neighbour.
 * @param[in] nearest_cm    The cluster's nearest distance.
 * @param[in] max_range_cm  Farthest distance that counts.
 * @param[in] depth_tol_cm  Allowed depth beyond the nearest point.
 * @param[in] jump_cm       Allowed step between neighbours.
 *
 * @return true if the neighbour joins the cluster.
 */
static bool
obstacle_profile_same (obstacle_profile_point_t const * p_from,
                       obstacle_profile_point_t const * p_to,
                       uint16_t nearest_cm, uint16_t max_range_cm,
                       uint16_t depth_tol_cm, uint16_t jump_cm)
{
    return ((obstacle_profile_in_range(p_to->distance_cm, max_range_cm))
            && (p_to->distance_cm <= (nearest_cm + depth_tol_cm))
            && (obstacle_profile_diff(p_to->distance_cm, p_from->distance_cm)
                <= jump_cm));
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
