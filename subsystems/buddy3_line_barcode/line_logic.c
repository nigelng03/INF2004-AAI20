#include "line_logic.h"
#include "config.h"

#define MIN_CONTRAST 300u           /* 12-bit counts (~7% of full scale) */

void line_calib_begin(line_calib_t *c) {
    for (int i = 0; i < 3; i++) {
        c->lo[i] = 4095;
        c->hi[i] = 0;
    }
    c->calibrated = false;
    c->outer_ok = false;
}

void line_calib_feed(line_calib_t *c, const uint16_t raw[3]) {
    for (int i = 0; i < 3; i++) {
        if (raw[i] < c->lo[i]) c->lo[i] = raw[i];
        if (raw[i] > c->hi[i]) c->hi[i] = raw[i];
    }
}

bool line_calib_finish(line_calib_t *c) {
    bool ok = c->hi[0] > c->lo[0] + MIN_CONTRAST && c->hi[1] > c->lo[1] + MIN_CONTRAST;
    c->outer_ok = c->hi[2] > c->lo[2] + MIN_CONTRAST;
    c->calibrated = ok;
    return ok;
}

void line_logic_reset(line_logic_t *l, uint32_t now_ms) {
    l->last_seen_ms = now_ms;
    l->dark = false;
    l->dark_since_ms = now_ms;
    l->last_side = 1;
}

void line_logic_init(line_logic_t *l, const line_calib_t *cal, uint32_t now_ms) {
    l->cal = *cal;
    l->black_active = l->white_active = l->latched = l->junction_pending = false;
    l->black_from_mm = l->white_from_mm = 0.0f;
    l->seq = 0;
    line_logic_reset(l, now_ms);
}

static float blackness(const line_calib_t *c, int i, uint16_t raw) {
    int32_t span = (int32_t)c->hi[i] - (int32_t)c->lo[i];
    if (span < 1) span = 1;
    float x = (float)((int32_t)raw - (int32_t)c->lo[i]) / (float)span;
    if (x < 0.0f) x = 0.0f;
    if (x > 1.0f) x = 1.0f;
    return LINE_BLACK_IS_HIGH ? x : 1.0f - x;
}

static uint32_t q16(float x) {                 /* 0..1 -> 0..15 */
    return (uint32_t)clamp_i32((int32_t)(x * 15.0f + 0.5f), 0, 15);
}

line_status_t line_logic_update(line_logic_t *l, const uint16_t raw[3],
                                uint32_t now_ms, float distance_mm, float *error_out) {
    line_status_t s = { .raw = 0 };
    float edge = blackness(&l->cal, 0, raw[0]);
    float center = blackness(&l->cal, 1, raw[1]);
    float outer = blackness(&l->cal, 2, raw[2]);
    float side = LINE_EDGE_ON_RIGHT ? -1.0f : 1.0f;   /* converts "toward edge" to "+ = left" */

    /* --- steering (straddle): the line sits between centre and edge sensor --- */
    if (edge >= LINE_GLIMPSE || center >= LINE_GLIMPSE) {
        l->last_seen_ms = now_ms;
    }
    float error = 0.0f;
    bool lost = false;
    if (edge >= LINE_SEEN || center >= LINE_SEEN) {
        float diff = (edge - center) * STRADDLE_GAIN;   /* + = line under the edge sensor */
        if (diff > 1.0f) diff = 1.0f;
        if (diff < -1.0f) diff = -1.0f;
        error = side * diff;
        l->last_side = (side * (diff >= 0.0f ? 1.0f : -1.0f)) > 0 ? 1 : -1;
    } else if ((uint32_t)(now_ms - l->last_seen_ms) > STRADDLE_BLIND_MS) {
        lost = true;                 /* both white for too long: centred and lost look alike */
    }

    /* --- crossing / junction: the line sensors (~24 mm apart on an 18 mm line)
     *     can only both be black when crossing another line --- */
    bool crossing = edge >= LINE_SEEN && center >= LINE_SEEN;
    if (crossing) {
        l->white_active = false;
        if (!l->black_active) {
            l->black_active = true;
            l->black_from_mm = distance_mm;
        }
        if (!l->latched && distance_mm - l->black_from_mm >= JUNCTION_CONFIRM_MM) {
            l->latched = true;
            l->junction_pending = true;
        }
    } else {
        l->black_active = false;
        if (l->latched) {
            if (!l->white_active) {
                l->white_active = true;
                l->white_from_mm = distance_mm;
            } else if (distance_mm - l->white_from_mm >= JUNCTION_CLEAR_MM) {
                l->latched = false;
            }
        }
    }

    /* --- off track: every sensor dark (no surface close enough to reflect) --- */
    bool dark = edge >= OFF_TRACK_LEVEL && center >= OFF_TRACK_LEVEL &&
                (!l->cal.outer_ok || outer >= OFF_TRACK_LEVEL);
    if (!dark) {
        l->dark = false;
    } else if (!l->dark) {
        l->dark = true;
        l->dark_since_ms = now_ms;
    }

    s.f.edge = q16(edge);
    s.f.center = q16(center);
    s.f.outer = q16(outer);
    s.f.error = clamp_i32((int32_t)(error * 15.0f + (error >= 0 ? 0.5f : -0.5f)), -15, 15);
    s.f.lost = lost;
    s.f.last_side = l->last_side > 0;
    s.f.crossing = crossing;
    s.f.junction = l->junction_pending;
    l->junction_pending = false;                 /* one-shot */
    s.f.off_track = l->dark && (uint32_t)(now_ms - l->dark_since_ms) >= OFF_TRACK_MS;
    s.f.calibrated = l->cal.calibrated;
    s.f.seq = l->seq++;
    if (error_out) *error_out = error;
    return s;
}
