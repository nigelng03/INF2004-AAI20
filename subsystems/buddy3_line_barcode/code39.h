/** @file code39.h
 *
 * @brief Code 39 decoding from measured bar/space widths (pure C,
 * host-tested).
 *
 * The track barcodes are Code 39 (the sheets photographed on 2026-11-03
 * read "A" and "Y"). Each character is 9 elements (5 bars, 4 spaces,
 * exactly 3 wide) plus a narrow gap; the code starts and ends with '*'. The
 * car may read it backwards, so both directions are tried.
 */

#ifndef CODE39_H
#define CODE39_H

#include <stdint.h>

#define CODE39_SYMBOLS   44u     /* Index 0..43 -> 6 bits (packed.h). */
#define CODE39_NO_SYMBOL 63u

char     code39_char(uint8_t index);
uint8_t  code39_index(char character);
uint16_t code39_pattern(uint8_t index);
uint16_t code39_merge_glitches(uint16_t * p_widths, uint16_t count,
                               uint16_t min_width);
int32_t  code39_decode(uint16_t const * p_widths, uint16_t count,
                       uint8_t min_ratio_x10, uint8_t * p_out,
                       uint8_t max_out);
uint16_t code39_encode(char const * p_text, uint16_t * p_widths,
                       uint16_t max_count);

#endif /* CODE39_H */

/*** end of file ***/
