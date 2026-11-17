/** @file line_logic.h
 *
 * @brief Line steering, crossing/junction and off-track logic (pure C,
 * host-tested). Port of the tuned MicroPython "straddle" mode: the line runs
 * BETWEEN the middle sensor and the edge sensor (right of it); each watches
 * for the black edge arriving under it.
 *
 * Sensor index: 0 = edge (right, GP28), 1 = centre (middle, GP27),
 *               2 = outer (L-bracket barcode sensor, GP26).
 * Raw values are 12-bit ADC counts (0..4095); high = black / no surface.
 */

#ifndef LINE_LOGIC_H
#define LINE_LOGIC_H

#include <stdbool.h>
#include <stdint.h>
#include "packed.h"

#define LINE_LOGIC_EDGE    0u
#define LINE_LOGIC_CENTER  1u
#define LINE_LOGIC_OUTER   2u
#define LINE_LOGIC_SENSORS 3u

/* Calibration: darkest and lightest reading per sensor. */
typedef struct
{
    uint16_t lo[LINE_LOGIC_SENSORS];   /* 12-bit ADC: 0..4095. */
    uint16_t hi[LINE_LOGIC_SENSORS];
    bool     calibrated;
    bool     outer_ok;                 /* Outer sensor saw enough contrast. */
} line_logic_calib_t;

/* Logic state kept between updates (private to the line task). */
typedef struct
{
    line_logic_calib_t cal;
    uint32_t           last_seen_ms;   /* Last glimpse of the line. */
    uint32_t           dark_since_ms;
    bool               dark;
    int8_t             last_side;      /* +1 = line last seen LEFT. */
    bool               black_active;
    bool               white_active;
    bool               latched;
    bool               junction_pending;
    float32_t          black_from_mm;
    float32_t          white_from_mm;
    uint8_t            seq;
} line_logic_t;

void                 line_logic_calib_begin(line_logic_calib_t * p_cal);
void                 line_logic_calib_feed(line_logic_calib_t * p_cal,
                                           uint16_t const * p_raw);
bool                 line_logic_calib_finish(line_logic_calib_t * p_cal);
void                 line_logic_init(line_logic_t * p_logic,
                                     line_logic_calib_t const * p_cal,
                                     uint32_t now_ms);
void                 line_logic_reset(line_logic_t * p_logic,
                                      uint32_t now_ms);
packed_line_status_t line_logic_update(line_logic_t * p_logic,
                                       uint16_t const * p_raw,
                                       uint32_t now_ms,
                                       float32_t distance_mm,
                                       float32_t * p_error_out);

#endif /* LINE_LOGIC_H */

/*** end of file ***/
