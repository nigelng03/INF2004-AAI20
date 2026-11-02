/*
 * line_logic.h - line steering, crossing/junction and off-track logic (pure C,
 * host-tested). Port of the tuned MicroPython "straddle" mode:
 * the line runs BETWEEN the middle sensor and the edge sensor (right of it);
 * each watches for the black edge arriving under it.
 *
 * Sensor index: 0 = edge (right, GP26), 1 = centre (middle, GP27),
 *               2 = outer (L-bracket barcode sensor, GP28).
 * Raw values are 12-bit ADC counts (0..4095); high = black / no surface.
 */
#ifndef LINE_LOGIC_H
#define LINE_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "packed.h"

typedef struct {
    uint16_t lo[3], hi[3];          /* 12-bit ADC: 0..4095 */
    bool calibrated;
    bool outer_ok;                  /* outer sensor saw enough contrast */
} line_calib_t;

typedef struct {
    line_calib_t cal;
    uint32_t last_seen_ms;          /* last time either line sensor glimpsed the line */
    uint32_t dark_since_ms;
    bool dark;
    int8_t last_side;               /* +1 = line last clearly seen LEFT, -1 = RIGHT */
    bool black_active, white_active, latched, junction_pending;
    float black_from_mm, white_from_mm;
    uint8_t seq;
} line_logic_t;

/* Calibration: feed samples while the car is slid across the line. */
void line_calib_begin(line_calib_t *c);
void line_calib_feed(line_calib_t *c, const uint16_t raw[3]);
bool line_calib_finish(line_calib_t *c);   /* false = not enough contrast */

void line_logic_init(line_logic_t *l, const line_calib_t *cal, uint32_t now_ms);
void line_logic_reset(line_logic_t *l, uint32_t now_ms);

/* One update. Returns the packed status; *error_out gets the full-resolution
 * steering error (-1..+1, + = line to the LEFT) used by the controller. The
 * packed status carries the same error quantised to 5 bits. */
line_status_t line_logic_update(line_logic_t *l, const uint16_t raw[3],
                                uint32_t now_ms, float distance_mm, float *error_out);

#endif
