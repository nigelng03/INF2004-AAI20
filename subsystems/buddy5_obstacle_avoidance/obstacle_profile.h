/** @file obstacle_profile.h
 *
 * @brief Obstacle width and side from a servo scan (pure C, host-tested).
 *
 * Angles: + = LEFT of straight ahead, in whole degrees, -45..+45.
 * Distances in cm; DISTANCE_NONE_CM (511) = no echo.
 */

#ifndef OBSTACLE_PROFILE_H
#define OBSTACLE_PROFILE_H

#include <stdint.h>
#include "packed.h"

/* One scan reading. */
typedef struct
{
    int8_t   angle_deg;
    uint16_t distance_cm;
} obstacle_profile_point_t;

packed_obstacle_profile_t
obstacle_profile_build(obstacle_profile_point_t * p_points, uint8_t count,
                       uint16_t max_range_cm, uint16_t depth_tol_cm,
                       uint16_t jump_cm, int16_t * p_left_extent_cm,
                       int16_t * p_right_extent_cm);

#endif /* OBSTACLE_PROFILE_H */

/*** end of file ***/
