#include "motion_calc.h"

#define PI_F 3.14159265f

float mm_per_count_from(float d0_cm, float d1_cm, float counts, float min_travel_cm) {
    if (counts <= 0.0f || d0_cm - d1_cm < min_travel_cm) {
        return 0.0f;
    }
    return (d0_cm - d1_cm) * 10.0f / counts;
}

void run_tracker_init(run_tracker_t *t) {
    t->in_run = false;
    t->run_len = 0;
    t->run_start = t->run_end = 0.0f;
    t->found = 0;
    t->mids[0] = t->mids[1] = 0.0f;
}

uint8_t run_tracker_add(run_tracker_t *t, float count, bool black, uint16_t min_run) {
    if (t->found >= 2) {
        return t->found;
    }
    if (black) {
        if (!t->in_run) {
            t->in_run = true;
            t->run_len = 0;
            t->run_start = count;
        }
        t->run_len++;
        t->run_end = count;
    } else if (t->in_run) {
        t->in_run = false;
        if (t->run_len >= min_run) {
            t->mids[t->found++] = (t->run_start + t->run_end) / 2.0f;
        }
    }
    return t->found;
}

float track_width_from(float counts_for_180, float mm_per_count) {
    return 2.0f * counts_for_180 * mm_per_count / PI_F;
}
