/*
 * obstacle_profile.h - obstacle width/side from a servo scan (pure C, host-tested).
 * Angles: + = LEFT of straight ahead, in whole degrees, -45..+45.
 * Distances in cm; DISTANCE_NONE_CM (511) = no echo.
 */
#ifndef OBSTACLE_PROFILE_H
#define OBSTACLE_PROFILE_H

#include <stdint.h>
#include "packed.h"

typedef struct {
    int8_t angle_deg;
    uint16_t distance_cm;
} scan_point_t;

/* points need not be sorted. Returns .f.valid = 0 if nothing is in range.
 * left_extent_cm / right_extent_cm (optional, may be NULL) return the lateral
 * offset of the obstacle's outer edges (left positive, right negative). */
obstacle_profile_t obstacle_profile(scan_point_t *points, uint8_t n,
                                    uint16_t max_range_cm, uint16_t depth_tol_cm,
                                    uint16_t jump_cm,
                                    int16_t *left_extent_cm, int16_t *right_extent_cm);

#endif
