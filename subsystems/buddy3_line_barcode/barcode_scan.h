/** @file barcode_scan.h
 *
 * @brief Buddy 3: decode a "*letter*" Code 39 barcode from the barcode IR
 * sensor's analog reading, sampled by distance (pure C, host-tested).
 *
 * The TCRT5000 sees a patch several millimetres wide, so on the track's
 * barcodes (narrow 2.9 mm, wide 9.4 mm) a run of thin bars blurs into one
 * grey plateau. Thick bars and wide spaces stay clear. Recordings of the
 * real sheets (2026-11-04) confirmed this. So the decoder:
 *  1. finds the 6 thick bars (every "*letter*" has exactly 6),
 *  2. for each letter A-Z, both reading directions and wide/narrow ratios
 *     2.2..3.6, fits the expected thick-bar centres to the found ones
 *     (smooth position model, so a gradual speed change is tolerated),
 *  3. among the good fits, picks the one whose wide space is the lightest
 *     space in each character (letters that differ only in where the wide
 *     space is, such as A, K and U, have identical thick bars).
 *
 * Input: one reading per bin; a bin is one wheel-encoder count (0.32 mm),
 * so hand-pushing speed does not matter. Black reads high.
 */

#ifndef BARCODE_SCAN_H
#define BARCODE_SCAN_H

#include <stdbool.h>
#include <stdint.h>
#include "packed.h"

#define BARCODE_SCAN_MAX_BINS 1024u   /* 325 mm at 0.32 mm per bin. */
#define BARCODE_SCAN_BARS     6u      /* Thick bars in "*letter*".    */

typedef struct
{
    uint16_t lo;                            /* Lightest smoothed reading. */
    uint16_t hi;                            /* Darkest smoothed reading.  */
    uint8_t  strong_peaks;                  /* Peaks above half way.      */
    uint8_t  bar_count;                     /* Thick bars used (0 or 6).  */
    uint16_t bars[BARCODE_SCAN_BARS];       /* Their bin positions.       */
    char     letter;                        /* 'A'..'Z', or 0 = none.     */
    bool     b_reversed;                    /* Read from the end.         */
    bool     b_by_position;                 /* Found by the 15-bar        */
                                            /* position fallback.         */
    uint16_t fit_x100;                      /* Fit error, narrow units.   */
    uint16_t narrow_x10;                    /* Narrow width, bins x 10.   */
} barcode_scan_result_t;

bool barcode_scan_decode(uint16_t const * p_bins, uint16_t count,
                         barcode_scan_result_t * p_result);

#endif /* BARCODE_SCAN_H */

/*** end of file ***/
