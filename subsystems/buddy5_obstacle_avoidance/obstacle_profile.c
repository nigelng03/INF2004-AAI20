#include "obstacle_profile.h"
#include <math.h>

#define DEG2RAD 0.017453292f

static int in_range(uint16_t d, uint16_t max_range_cm) {
    return d != DISTANCE_NONE_CM && d <= max_range_cm;
}

obstacle_profile_t obstacle_profile(scan_point_t *p, uint8_t n,
                                    uint16_t max_range_cm, uint16_t depth_tol_cm,
                                    uint16_t jump_cm,
                                    int16_t *left_extent_cm, int16_t *right_extent_cm) {
    obstacle_profile_t out = { .raw = 0 };
    if (n == 0) return out;

    /* sort by angle, right (-) to left (+) */
    for (uint8_t i = 1; i < n; i++) {
        scan_point_t key = p[i];
        int j = i - 1;
        while (j >= 0 && p[j].angle_deg > key.angle_deg) {
            p[j + 1] = p[j];
            j--;
        }
        p[j + 1] = key;
    }

    int nearest_i = -1;
    for (uint8_t i = 0; i < n; i++) {
        if (in_range(p[i].distance_cm, max_range_cm) &&
            (nearest_i < 0 || p[i].distance_cm < p[nearest_i].distance_cm)) {
            nearest_i = i;
        }
    }
    if (nearest_i < 0) return out;
    uint16_t nearest = p[nearest_i].distance_cm;

    /* grow the cluster while neighbours look like the same object */
    #define SAME(a, b) (in_range(p[b].distance_cm, max_range_cm) && \
                        p[b].distance_cm <= nearest + depth_tol_cm && \
                        abs_diff(p[b].distance_cm, p[a].distance_cm) <= jump_cm)
    #define abs_diff(x, y) ((x) > (y) ? (x) - (y) : (y) - (x))
    int lo = nearest_i, hi = nearest_i;
    while (lo > 0 && SAME(lo, lo - 1)) lo--;
    while (hi < n - 1 && SAME(hi, hi + 1)) hi++;
    #undef SAME
    #undef abs_diff

    float lat_min = 1e9f, lat_max = -1e9f;
    for (int i = lo; i <= hi; i++) {
        float lat = (float)p[i].distance_cm * sinf((float)p[i].angle_deg * DEG2RAD);
        if (lat < lat_min) lat_min = lat;
        if (lat > lat_max) lat_max = lat;
    }

    /* clearance beyond each edge: nearest echo outside the cluster (none = open) */
    uint16_t right_clear = 0xFFFF, left_clear = 0xFFFF;
    for (int i = 0; i < lo; i++)
        if (in_range(p[i].distance_cm, max_range_cm) && p[i].distance_cm < right_clear)
            right_clear = p[i].distance_cm;
    for (int i = hi + 1; i < n; i++)
        if (in_range(p[i].distance_cm, max_range_cm) && p[i].distance_cm < left_clear)
            left_clear = p[i].distance_cm;

    out.f.distance_cm = (uint32_t)clamp_i32(nearest, 0, 255);
    out.f.width_cm = (uint32_t)clamp_i32((int32_t)(lat_max - lat_min + 0.5f), 0, 255);
    out.f.right_edge = (uint32_t)clamp_i32((p[lo].angle_deg + 45) / 5, 0, 18);
    out.f.left_edge = (uint32_t)clamp_i32((p[hi].angle_deg + 45) / 5, 0, 18);
    out.f.side_left = left_clear >= right_clear;
    out.f.valid = 1;
    if (left_extent_cm) *left_extent_cm = (int16_t)(lat_max + (lat_max >= 0 ? 0.5f : -0.5f));
    if (right_extent_cm) *right_extent_cm = (int16_t)(lat_min + (lat_min >= 0 ? 0.5f : -0.5f));
    return out;
}
