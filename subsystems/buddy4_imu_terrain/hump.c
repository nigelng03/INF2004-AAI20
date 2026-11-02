#include "hump.h"
#include <math.h>

#define DEG2RAD 0.017453292f

void hump_init(hump_detector_t *h, float start_deg, float end_deg, float settle_mm) {
    h->start_deg = start_deg;
    h->end_deg = end_deg;
    h->settle_mm = settle_mm;
    h->active = false;
    h->have_last = false;
    h->last_dist = h->height_mm = h->peak_mm = h->max_pitch = 0.0f;
    h->start_dist = h->flat_mm = 0.0f;
}

hump_result_t hump_update(hump_detector_t *h, float pitch_deg, float distance_mm) {
    hump_result_t out = { .raw = 0 };
    float ds = h->have_last ? distance_mm - h->last_dist : 0.0f;
    h->last_dist = distance_mm;
    h->have_last = true;

    if (!h->active) {
        if (fabsf(pitch_deg) < h->start_deg) {
            return out;
        }
        h->active = true;
        h->height_mm = h->peak_mm = h->max_pitch = h->flat_mm = 0.0f;
        h->max_up = h->max_down = 0.0f;
        h->start_dist = distance_mm - ds;
    }
    h->height_mm += sinf(pitch_deg * DEG2RAD) * ds;
    if (h->height_mm > h->peak_mm) h->peak_mm = h->height_mm;
    if (fabsf(pitch_deg) > h->max_pitch) h->max_pitch = fabsf(pitch_deg);
    if (pitch_deg > h->max_up) h->max_up = pitch_deg;
    if (-pitch_deg > h->max_down) h->max_down = -pitch_deg;

    if (fabsf(pitch_deg) < h->end_deg) {
        h->flat_mm += fabsf(ds);
        if (h->flat_mm >= h->settle_mm) {
            h->active = false;
            if (h->max_up < h->start_deg || h->max_down < h->start_deg) {
                return out;                /* one-sided tilt: an acceleration, not a hump */
            }
            float length = fabsf(distance_mm - h->start_dist) - h->flat_mm;
            out.f.peak_mm = (uint32_t)clamp_i32((int32_t)(h->peak_mm + 0.5f), 0, 255);
            out.f.length_4mm = (uint32_t)clamp_i32((int32_t)(length / 4.0f + 0.5f), 0, 255);
            out.f.max_pitch = (uint32_t)clamp_i32((int32_t)(h->max_pitch + 0.5f), 0, 63);
            out.f.valid = 1;
        }
    } else {
        h->flat_mm = 0.0f;
    }
    return out;
}
