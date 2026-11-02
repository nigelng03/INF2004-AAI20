#include "code39.h"
#include <string.h>

/* 9 elements: bar, space, bar, space, bar, space, bar, space, bar.
 * Bit 8 = first element ... bit 0 = last; 1 = wide. Exactly 3 bits set. */
static const char SYMBOLS[CODE39_SYMBOLS + 1] =
    "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-. *$/+%";

static const uint16_t PATTERNS[CODE39_SYMBOLS] = {
    0x034, 0x121, 0x061, 0x160, 0x031, 0x130, 0x070, 0x025, 0x124, 0x064, /* 0-9 */
    0x109, 0x049, 0x148, 0x019, 0x118, 0x058, 0x00D, 0x10C, 0x04C, 0x01C, /* A-J */
    0x103, 0x043, 0x142, 0x013, 0x112, 0x052, 0x007, 0x106, 0x046, 0x016, /* K-T */
    0x181, 0x0C1, 0x1C0, 0x091, 0x190, 0x0D0,                             /* U-Z */
    0x085, 0x184, 0x0C4, 0x094, 0x0A8, 0x0A2, 0x08A, 0x02A                /* -. *$/+% */
};

#define STAR_INDEX 39

char code39_char(uint8_t index) {
    return index < CODE39_SYMBOLS ? SYMBOLS[index] : '?';
}

uint8_t code39_index(char c) {
    for (uint8_t i = 0; i < CODE39_SYMBOLS; i++) {
        if (SYMBOLS[i] == c) {
            return i;
        }
    }
    return CODE39_NO_SYMBOL;
}

uint16_t code39_merge_glitches(uint16_t *w, uint16_t n, uint16_t min_width) {
    int changed = 1;
    while (changed && n > 2) {
        changed = 0;
        for (uint16_t i = 1; i + 1 < n; i++) {
            if (w[i] < min_width) {
                uint32_t merged = (uint32_t)w[i - 1] + w[i] + w[i + 1];
                w[i - 1] = merged > 0xFFFF ? 0xFFFF : (uint16_t)merged;
                memmove(&w[i], &w[i + 2], (size_t)(n - i - 2) * sizeof(uint16_t));
                n -= 2;
                changed = 1;
                break;
            }
        }
    }
    /* glitches at either end: drop them together with their neighbour */
    while (n >= 2 && w[0] < min_width) {
        memmove(&w[0], &w[2], (size_t)(n - 2) * sizeof(uint16_t));
        n -= 2;
    }
    while (n >= 2 && w[n - 1] < min_width) {
        n -= 2;
    }
    return n;
}

/* Classify 9 widths: the 3 widest are wide. Returns symbol index or -1. */
static int decode_char(const uint16_t *g, uint8_t min_ratio_x10) {
    uint8_t order[9];
    for (uint8_t i = 0; i < 9; i++) {
        order[i] = i;
    }
    /* insertion sort by width (9 elements) */
    for (uint8_t i = 1; i < 9; i++) {
        uint8_t key = order[i];
        int8_t j = (int8_t)(i - 1);
        while (j >= 0 && g[order[j]] > g[key]) {
            order[j + 1] = order[j];
            j--;
        }
        order[j + 1] = key;
    }
    uint32_t narrow_max = g[order[5]];
    uint32_t wide_min = g[order[6]];
    if (wide_min * 10u < narrow_max * min_ratio_x10) {
        return -1;
    }
    uint16_t bits = 0;
    for (uint8_t k = 6; k < 9; k++) {
        bits |= (uint16_t)(1u << (8 - order[k]));
    }
    for (int s = 0; s < CODE39_SYMBOLS; s++) {
        if (PATTERNS[s] == bits) {
            return s;
        }
    }
    return -1;
}

static int decode_direction(const uint16_t *w, uint16_t n, uint8_t min_ratio_x10,
                            uint8_t *out, uint8_t max_out) {
    if (n < 29 || (n + 1) % 10 != 0) {
        return -1;
    }
    uint16_t chars = (uint16_t)((n + 1) / 10);
    uint8_t first = 0, count = 0;
    for (uint16_t c = 0; c < chars; c++) {
        int s = decode_char(&w[c * 10], min_ratio_x10);
        if (s < 0) {
            return -1;
        }
        if (c == 0) {
            first = (uint8_t)s;
        } else if (c == chars - 1) {
            if (first != STAR_INDEX || s != STAR_INDEX) {
                return -1;
            }
        } else {
            if (count >= max_out) {
                return -1;
            }
            out[count++] = (uint8_t)s;
        }
    }
    return count;
}

int code39_decode(const uint16_t *widths, uint16_t n, uint8_t min_ratio_x10,
                  uint8_t *out, uint8_t max_out) {
    int r = decode_direction(widths, n, min_ratio_x10, out, max_out);
    if (r >= 0) {
        return r;
    }
    if (n > 64) {
        return -1;                 /* reverse buffer limit; real codes are short */
    }
    uint16_t rev[64];
    for (uint16_t i = 0; i < n; i++) {
        rev[i] = widths[n - 1 - i];
    }
    return decode_direction(rev, n, min_ratio_x10, out, max_out);
}

uint16_t code39_encode(const char *text, uint16_t *widths, uint16_t max) {
    uint16_t n = 0;
    size_t len = strlen(text);
    for (size_t i = 0; i < len + 2; i++) {
        char c = (i == 0 || i == len + 1) ? '*' : text[i - 1];
        uint8_t s = code39_index(c);
        if (s == CODE39_NO_SYMBOL) {
            return 0;
        }
        if (i > 0) {
            if (n >= max) return 0;
            widths[n++] = 1;       /* inter-character gap */
        }
        for (int b = 8; b >= 0; b--) {
            if (n >= max) return 0;
            widths[n++] = (PATTERNS[s] >> b) & 1u ? 3 : 1;
        }
    }
    return n;
}
