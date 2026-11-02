/*
 * storage.h - calibrations kept in the last 4 KB flash sector (survive power-off).
 */
#ifndef STORAGE_H
#define STORAGE_H

#include <stdbool.h>
#include "line_logic.h"

typedef struct {
    line_calib_t line;
    float mm_per_count;
    float track_width_mm;
    bool motion_calibrated;
} stored_calibration_t;

bool storage_load(stored_calibration_t *out);         /* false = nothing valid stored */
bool storage_save(const stored_calibration_t *in);

#endif
