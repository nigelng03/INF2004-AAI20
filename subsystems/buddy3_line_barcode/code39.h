/*
 * code39.h - Code 39 decoding from measured bar/space widths (pure C, host-tested).
 *
 * The track barcodes are Code 39 (centre sheet "Z", right sheet "Y", verified
 * from a photo). Each character is 9 elements (5 bars, 4 spaces, exactly 3 wide)
 * plus a narrow gap; the code starts and ends with '*'. The car may read it
 * backwards, so both directions are tried.
 */
#ifndef CODE39_H
#define CODE39_H

#include <stdint.h>

#define CODE39_SYMBOLS 44          /* index 0..43 -> 6 bits (see packed.h) */
#define CODE39_NO_SYMBOL 63u

/* Symbol index (0..43) -> ASCII character, or '?' if out of range. */
char code39_char(uint8_t index);

/* ASCII -> symbol index, or CODE39_NO_SYMBOL. */
uint8_t code39_index(char c);

/* Merge noise pulses shorter than min_width into their neighbours (in place).
 * Returns the new element count. */
uint16_t code39_merge_glitches(uint16_t *widths, uint16_t n, uint16_t min_width);

/* Decode alternating bar/space widths (starting and ending with a bar).
 * min_ratio_x10: a wide element must be at least this/10 times the widest
 * narrow one (15 = 1.5x). Writes the symbol indices between the * marks into
 * out (up to max_out). Returns the number of characters, or -1 if invalid. */
int code39_decode(const uint16_t *widths, uint16_t n, uint8_t min_ratio_x10,
                  uint8_t *out, uint8_t max_out);

/* Encode text into widths (narrow = 1 unit, wide = 3) for tests.
 * Returns the number of widths written, or 0 if it doesn't fit / bad char. */
uint16_t code39_encode(const char *text, uint16_t *widths, uint16_t max);

#endif
