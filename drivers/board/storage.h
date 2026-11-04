/** @file storage.h
 *
 * @brief Calibrations kept in the last 4 KB flash sector, so they survive
 * power-off and reflashing.
 */

#ifndef STORAGE_H
#define STORAGE_H

#include <stdbool.h>
#include "line_logic.h"
#include "packed.h"

/* What is saved in flash. Written and read only by this firmware. */
typedef struct
{
    line_logic_calib_t line;
    float32_t          mm_per_count;
    float32_t          track_width_mm;
    bool               motion_calibrated;
} storage_calibration_t;

bool storage_load(storage_calibration_t * p_out);
bool storage_save(storage_calibration_t const * p_in);

#endif /* STORAGE_H */

/*** end of file ***/
