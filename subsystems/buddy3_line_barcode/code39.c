/** @file code39.c
 *
 * @brief Code 39 decoder (both reading directions) and a test encoder.
 *
 * Reference: Code 39 symbology, ISO/IEC 16388.
 */

#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "code39.h"

#define ELEMENTS_PER_CHAR  9u     /* 5 bars + 4 spaces.              */
#define WIDE_PER_CHAR      3u     /* Exactly 3 of the 9 are wide.    */
#define CHAR_PITCH         10u    /* 9 elements + 1 inter-char gap.  */
#define MIN_CODE_ELEMENTS  29u    /* "*", one character, "*".        */
#define REVERSE_MAX        64u    /* Reverse buffer; codes are short. */
#define STAR_INDEX         39u
#define RATIO_SCALE        10u
#define NARROW_WIDTH       1u
#define WIDE_WIDTH         3u
#define FIRST_ELEMENT_BIT  8u
#define WIDTH_MAX          0xFFFFu
#define DECODE_FAILED      (-1)
#define GUARD_CHARS        2u     /* The two '*' marks.              */

/* 9 elements: bar, space, bar, space, bar, space, bar, space, bar.
 * Bit 8 = first element ... bit 0 = last; 1 = wide. Exactly 3 bits set.
 */
static char const     g_symbols[CODE39_SYMBOLS + 1u] =
    "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-. *$/+%";

static uint16_t const g_patterns[CODE39_SYMBOLS] =
{
    0x034u, 0x121u, 0x061u, 0x160u, 0x031u,         /* 0-4.       */
    0x130u, 0x070u, 0x025u, 0x124u, 0x064u,         /* 5-9.       */
    0x109u, 0x049u, 0x148u, 0x019u, 0x118u,         /* A-E.       */
    0x058u, 0x00Du, 0x10Cu, 0x04Cu, 0x01Cu,         /* F-J.       */
    0x103u, 0x043u, 0x142u, 0x013u, 0x112u,         /* K-O.       */
    0x052u, 0x007u, 0x106u, 0x046u, 0x016u,         /* P-T.       */
    0x181u, 0x0C1u, 0x1C0u, 0x091u, 0x190u, 0x0D0u, /* U-Z.       */
    0x085u, 0x184u, 0x0C4u, 0x094u,                 /* - . space *. */
    0x0A8u, 0x0A2u, 0x08Au, 0x02Au                  /* $ / + %.   */
};

static int32_t code39_decode_char(uint16_t const * p_widths,
                                  uint8_t min_ratio_x10);
static int32_t code39_decode_direction(uint16_t const * p_widths,
                                       uint16_t count, uint8_t min_ratio_x10,
                                       uint8_t * p_out, uint8_t max_out);

/*!
 * @brief Symbol index to ASCII character.
 *
 * @param[in] index  Symbol index 0..43.
 *
 * @return The character, or '?' if the index is out of range.
 */
char
code39_char (uint8_t index)
{
    return ((index < CODE39_SYMBOLS) ? g_symbols[index] : '?');
}

/*!
 * @brief The 9-element wide/narrow pattern of a symbol.
 *
 * @param[in] index  Symbol index 0..43.
 *
 * @return Bit 8 = first element ... bit 0 = last, 1 = wide; 0 if the index
 *         is out of range.
 */
uint16_t
code39_pattern (uint8_t index)
{
    return ((index < CODE39_SYMBOLS) ? g_patterns[index] : 0u);
}

/*!
 * @brief ASCII character to symbol index.
 *
 * @param[in] character  The character.
 *
 * @return Its index 0..43, or CODE39_NO_SYMBOL.
 */
uint8_t
code39_index (char character)
{
    uint8_t result = CODE39_NO_SYMBOL;

    for (uint8_t index = 0u; (index < CODE39_SYMBOLS)
         && (CODE39_NO_SYMBOL == result); index++)
    {
        if (g_symbols[index] == character)
        {
            result = index;
        }
    }

    return (result);
}

/*!
 * @brief Merge noise pulses shorter than min_width into their neighbours.
 *
 * @param[in,out] p_widths   Alternating element widths (edited in place).
 * @param[in]     count      Number of widths.
 * @param[in]     min_width  Narrower elements are noise.
 *
 * @return The new number of widths.
 */
uint16_t
code39_merge_glitches (uint16_t * p_widths, uint16_t count,
                       uint16_t min_width)
{
    uint32_t length    = count;
    bool     b_changed = true;

    while (b_changed && (length > 2u))
    {
        uint32_t index = 1u;

        b_changed = false;

        while ((!b_changed) && ((index + 1u) < length))
        {
            if (p_widths[index] < min_width)
            {
                uint32_t merged = (uint32_t) p_widths[index - 1u]  /* Cast. */
                                  + p_widths[index] + p_widths[index + 1u];

                /* Cast: merged is limited to 0xFFFF first. */
                p_widths[index - 1u] = (uint16_t) ((merged > WIDTH_MAX)
                                                   ? WIDTH_MAX : merged);
                memmove(&p_widths[index], &p_widths[index + 2u],
                        (length - index - 2u) * sizeof(uint16_t));
                length   -= 2u;
                b_changed = true;
            }
            else
            {
                index++;
            }
        }
    }

    /* Glitches at either end: drop them together with their neighbour. */
    while ((length >= 2u) && (p_widths[0] < min_width))
    {
        memmove(&p_widths[0], &p_widths[2], (length - 2u) * sizeof(uint16_t));
        length -= 2u;
    }

    while ((length >= 2u) && (p_widths[length - 1u] < min_width))
    {
        length -= 2u;
    }

    /* Cast: length never grows above the uint16_t count it started from. */
    return ((uint16_t) length);
}

/*!
 * @brief Decode alternating bar/space widths (starting and ending with a
 * bar), trying both reading directions.
 *
 * @param[in]  p_widths       The widths.
 * @param[in]  count          Number of widths.
 * @param[in]  min_ratio_x10  A wide element must be at least this/10 times
 *                            the widest narrow one (15 = 1.5x).
 * @param[out] p_out          Symbol indices between the * marks.
 * @param[in]  max_out        Room in p_out.
 *
 * @return The number of characters, or -1 if invalid.
 */
int32_t
code39_decode (uint16_t const * p_widths, uint16_t count,
               uint8_t min_ratio_x10, uint8_t * p_out, uint8_t max_out)
{
    int32_t result = code39_decode_direction(p_widths, count, min_ratio_x10,
                                             p_out, max_out);

    if ((result < 0) && (count <= REVERSE_MAX))
    {
        uint16_t reversed[REVERSE_MAX];

        for (uint32_t index = 0u; index < count; index++)
        {
            reversed[index] = p_widths[count - 1u - index];
        }

        result = code39_decode_direction(reversed, count, min_ratio_x10,
                                         p_out, max_out);
    }

    return (result);
}

/*!
 * @brief Encode text into widths (narrow = 1 unit, wide = 3), for tests.
 *
 * @param[in]  p_text     The characters between the * marks.
 * @param[out] p_widths   Receives the widths.
 * @param[in]  max_count  Room in p_widths.
 *
 * @return The number of widths written, or 0 if it doesn't fit or a
 *         character has no Code 39 symbol.
 */
uint16_t
code39_encode (char const * p_text, uint16_t * p_widths, uint16_t max_count)
{
    size_t   length = strlen(p_text);
    uint32_t count  = 0u;
    bool     b_ok   = true;

    for (size_t index = 0u; b_ok && (index < (length + GUARD_CHARS));
         index++)
    {
        char     character = ((0u == index) || ((length + 1u) == index))
                             ? '*' : p_text[index - 1u];
        uint8_t  symbol    = code39_index(character);
        uint32_t needed    = (index > 0u) ? CHAR_PITCH : ELEMENTS_PER_CHAR;

        if (CODE39_NO_SYMBOL == symbol)
        {
            b_ok = false;
        }
        else if ((count + needed) > max_count)
        {
            b_ok = false;
        }
        else
        {
            if (index > 0u)
            {
                p_widths[count] = NARROW_WIDTH;   /* Inter-character gap. */
                count++;
            }

            for (uint32_t step = 0u; step < ELEMENTS_PER_CHAR; step++)
            {
                uint32_t bit = FIRST_ELEMENT_BIT - step;

                p_widths[count] = (0u != ((g_patterns[symbol] >> bit) & 1u))
                                  ? WIDE_WIDTH : NARROW_WIDTH;
                count++;
            }
        }
    }

    /* Cast: count <= max_count, a uint16_t. */
    return (b_ok ? (uint16_t) count : 0u);
}

/*!
 * @brief Classify 9 widths: the 3 widest are wide.
 *
 * @param[in] p_widths       9 element widths.
 * @param[in] min_ratio_x10  Required wide/narrow contrast x10.
 *
 * @return The symbol index, or -1.
 */
static int32_t
code39_decode_char (uint16_t const * p_widths, uint8_t min_ratio_x10)
{
    uint8_t  order[ELEMENTS_PER_CHAR];
    uint32_t narrow_max;
    uint32_t wide_min;
    uint16_t bits   = 0u;
    int32_t  result = DECODE_FAILED;

    for (uint8_t index = 0u; index < ELEMENTS_PER_CHAR; index++)
    {
        order[index] = index;
    }

    /* Insertion sort of the element indices by width. */
    for (uint32_t index = 1u; index < ELEMENTS_PER_CHAR; index++)
    {
        uint8_t  key  = order[index];
        uint32_t slot = index;

        while ((slot > 0u) && (p_widths[order[slot - 1u]] > p_widths[key]))
        {
            order[slot] = order[slot - 1u];
            slot--;
        }

        order[slot] = key;
    }

    narrow_max = p_widths[order[ELEMENTS_PER_CHAR - WIDE_PER_CHAR - 1u]];
    wide_min   = p_widths[order[ELEMENTS_PER_CHAR - WIDE_PER_CHAR]];

    if ((wide_min * RATIO_SCALE) >= (narrow_max * min_ratio_x10))
    {
        for (uint32_t rank = ELEMENTS_PER_CHAR - WIDE_PER_CHAR;
             rank < ELEMENTS_PER_CHAR; rank++)
        {
            /* Cast: a single bit 0..8 fits 16 bits. */
            bits |= (uint16_t) (1u << (FIRST_ELEMENT_BIT - order[rank]));
        }

        for (uint32_t symbol = 0u; (symbol < CODE39_SYMBOLS)
             && (DECODE_FAILED == result); symbol++)
        {
            if (g_patterns[symbol] == bits)
            {
                /* Cast: symbol is 0..43. */
                result = (int32_t) symbol;
            }
        }
    }

    return (result);
}

/*!
 * @brief Decode one reading direction: "*", characters, "*".
 *
 * @param[in]  p_widths       The widths.
 * @param[in]  count          Number of widths.
 * @param[in]  min_ratio_x10  Required wide/narrow contrast x10.
 * @param[out] p_out          Symbol indices between the * marks.
 * @param[in]  max_out        Room in p_out.
 *
 * @return The number of characters, or -1 if invalid.
 */
static int32_t
code39_decode_direction (uint16_t const * p_widths, uint16_t count,
                         uint8_t min_ratio_x10, uint8_t * p_out,
                         uint8_t max_out)
{
    int32_t result = DECODE_FAILED;

    if ((count >= MIN_CODE_ELEMENTS) && (0u == ((count + 1u) % CHAR_PITCH)))
    {
        uint32_t chars = (count + 1u) / CHAR_PITCH;
        uint32_t found = 0u;
        int32_t  first = DECODE_FAILED;
        bool     b_ok  = true;

        for (uint32_t index = 0u; b_ok && (index < chars); index++)
        {
            int32_t symbol = code39_decode_char(&p_widths[index * CHAR_PITCH],
                                                min_ratio_x10);

            if (symbol < 0)
            {
                b_ok = false;
            }
            else if (0u == index)
            {
                first = symbol;
            }
            else if ((chars - 1u) == index)
            {
                /* Casts: both indices are 0..43, so they fit int32_t. */
                b_ok = (((int32_t) STAR_INDEX) == first)
                       && (((int32_t) STAR_INDEX) == symbol);
            }
            else if (found >= max_out)
            {
                b_ok = false;
            }
            else
            {
                /* Cast: symbol is 0..43. */
                p_out[found] = (uint8_t) symbol;
                found++;
            }
        }

        if (b_ok)
        {
            /* Cast: found <= max_out, a uint8_t. */
            result = (int32_t) found;
        }
    }

    return (result);
}

/*** end of file ***/
