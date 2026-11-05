/** @file obstacle_profile.h
 *
 * @brief Obstacle location, width, clearance and bypass side from a servo
 * scan (pure C, host-tested).
 *
 * Angles: + = LEFT of straight ahead, in whole degrees, -45..+45.
 * Distances in cm; DISTANCE_NONE_CM (511) = no echo.
 *
 * 1. The obstacle is the nearest echo within +-path_deg of straight ahead
 *    (the thing the car would hit), grown sideways while neighbours look
 *    like the same object. Things only off to the side are not "the
 *    obstacle" (a first version took the nearest echo anywhere and profiled
 *    the car's own wires).
 * 2. Each edge is half-way between the last angle that saw the obstacle and
 *    the next angle out, then moved inwards by beam_half_deg. Measured on
 *    the car (2026-11-05): a ~28 cm flat box at 33 cm reads 26 cm with no
 *    beam correction, but a ~8 cm round bottle reads ~17 cm (a curved
 *    surface echoes over a wider angle). No correction is used: a round
 *    obstacle reads too wide, which only makes the bypass wider (safe).
 * 3. Clearance on each side = sideways gap from the obstacle's edge to the
 *    nearest other echo on that side that is no farther ahead than the
 *    obstacle + zone_cm (farther things do not block the bypass). No such
 *    echo = open. A side is blocked if its gap is below need_cm, or if the
 *    obstacle reaches that end of the scan (nothing is known beyond it).
 * 4. Side: the only free one; if both are free, the one needing the
 *    smaller sideways move (least deviation from the route). Both blocked:
 *    the caller stops.
 */

#ifndef OBSTACLE_PROFILE_H
#define OBSTACLE_PROFILE_H

#include <stdbool.h>
#include <stdint.h>
#include "packed.h"

#define OBSTACLE_OPEN_CM 255     /* Clearance when nothing limits it. */

/* One scan reading. */
typedef struct
{
    int8_t   angle_deg;
    uint16_t distance_cm;
} obstacle_profile_point_t;

/* Profiling settings. */
typedef struct
{
    uint16_t max_range_cm;   /* Farther readings are ignored.             */
    uint16_t depth_tol_cm;   /* The obstacle spans at most this depth.    */
    uint16_t jump_cm;        /* Larger steps between neighbours split it. */
    int8_t   path_deg;       /* The obstacle is found within +-this.      */
    int8_t   beam_half_deg;  /* Beam spread removed from each edge.       */
    uint16_t zone_cm;        /* Only this far beyond it limits clearance. */
    uint16_t need_cm;        /* Gap the car needs to pass on a side.      */
} obstacle_profile_config_t;

/* Profile details that do not fit the packed result. */
typedef struct
{
    int16_t left_extent_cm;   /* Sideways position of the left edge.     */
    int16_t right_extent_cm;  /* ... of the right edge (+ = left).       */
    int16_t left_clear_cm;    /* Gap beside the left edge (or OPEN).     */
    int16_t right_clear_cm;   /* Gap beside the right edge (or OPEN).    */
    int8_t  echo_left_deg;    /* Last angle that still saw it, left.     */
    int8_t  echo_right_deg;   /* ... right (for the fine scan).          */
    bool    b_left_unseen;    /* It reaches the scan's left end: what is */
    bool    b_right_unseen;   /* beyond is unknown, so that side counts  */
                              /* as blocked.                             */
} obstacle_profile_detail_t;

packed_obstacle_profile_t
obstacle_profile_build(obstacle_profile_point_t * p_points, uint8_t count,
                       obstacle_profile_config_t const * p_config,
                       obstacle_profile_detail_t * p_detail);

#endif /* OBSTACLE_PROFILE_H */

/*** end of file ***/
