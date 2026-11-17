/** @file barcode_scan.c
 *
 * @brief Decode "*letter*" from distance-sampled analog readings of the
 * barcode IR sensor. The method is described in barcode_scan.h.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "barcode_scan.h"
#include "code39.h"

#define SMOOTH_RADIUS    3u       /* Moving average over 7 bins (~2 mm). */
#define MIN_SPAN         200.0f   /* ADC counts between light and dark.  */
#define MAX_PEAKS        32u
#define PEAK_PROMINENCE  0.08f    /* Fractions of the light-dark span.   */
#define HALF_LEVEL       0.5f
#define HEIGHT_GAP       0.12f    /* 6th vs 7th peak height.             */
#define WIDTH_GAP        1.4f     /* 6th vs 7th peak width (fallback).   */
#define ELEMENTS         29u      /* '*', letter, '*' and 2 gaps.        */
#define CHARS            3u
#define CHAR_ELEMENTS    9u
#define FIRST_BIT        8u       /* Pattern bit of the first element.   */
#define RATIO_FIRST_X10  22u      /* Wide/narrow ratios tried: 2.2..3.6. */
#define RATIO_LAST_X10   36u
#define RATIO_SCALE      10.0f
#define FIT_TOLERANCE    0.25f    /* RMS fit error, narrow units: real */
                                  /* reads 0.11-0.13, a misread 0.34.  */
#define POOL_MARGIN      0.3f     /* Fits this close to the best compete. */
#define MAX_SPEED_CHANGE 0.6f     /* Scale change allowed across a code. */
#define SPACE_WINDOW     0.3f     /* Narrow units around a space centre. */
#define ERROR_WEIGHT     2.0f
#define MIN_LIGHTER      0.05f    /* Wide space lighter by this x span.  */
#define MIN_NARROW_BINS  3.0f     /* 1 mm.                               */
#define MAX_NARROW_BINS  60.0f    /* 19 mm, or a slow push by time.      */
#define LETTERS          26u
#define DIRECTIONS       2u
#define GAP_CHAR         3u       /* Char field value for a gap.         */
#define INFO_BAR         0x01u
#define INFO_WIDE        0x02u
#define INFO_CHAR_SHIFT  2u
#define INFO_CHAR_MASK   0x03u
#define LETTER_CHAR      1u       /* The middle character.               */
#define NO_SCORE         1.0e9f
#define X100             100.0f
#define X10              10.0f
#define HALF             0.5f
#define POS_BARS         15u      /* Bars in "*letter*".                 */
#define POS_MAX_PEAKS    18u      /* More: the weakest are dropped first. */
#define POS_GROUP_GAP    3.5f     /* Split peaks at gaps > this x median. */
#define POS_QUICK_RATIOS 2u       /* Quick pass ratios: 2.4 and 3.0.      */
#define POS_QUICK_RATIO_FIRST 2.4f
#define POS_QUICK_RATIO_STEP  0.6f
#define POS_REFINE       3u       /* Best letters refined over all ratios. */
#define POS_DARK_WEIGHT  1.0f     /* Score = fit error - this x (wide   */
                                  /* bars' darkness - narrow bars').    */
#define POS_TOLERANCE    0.30f    /* Track runs: F fitted 0.20-0.28.     */
#define POS_MARGIN       0.04f    /* Score lead over the next letter.     */

typedef struct
{
    uint16_t  position;           /* Bin of the maximum. */
    float32_t height;             /* 0..1 of the span.   */
    uint16_t  width;              /* Bins above half way. */
} barcode_scan_peak_t;

typedef struct
{
    float32_t offset;             /* Bin site the mean expected centre.  */
    float32_t scale;              /* Bins per narrow unit there.       */
    float32_t curve;              /* Bins per narrow unit squared.     */
    float32_t mean;               /* Mean expected centre (units).     */
    float32_t ratio;              /* Wide/narrow ratio of this fit.    */
    float32_t error;              /* RMS error, narrow units.          */
    bool      b_valid;
} barcode_scan_fit_t;

static float32_t           g_smooth[BARCODE_SCAN_MAX_BINS];
static barcode_scan_peak_t g_peaks[MAX_PEAKS];
static barcode_scan_fit_t  g_fits[LETTERS][DIRECTIONS];

static void      barcode_scan_smooth(uint16_t const * p_bins,
                                     uint16_t count);
static uint16_t  barcode_scan_find_peaks(uint16_t count, float32_t light,
                                         float32_t span);
static void      barcode_scan_measure_peaks(uint16_t peaks, uint16_t count,
                                            float32_t mid);
static bool      barcode_scan_pick_bars(uint16_t peaks, uint16_t * p_bars);
static void      barcode_scan_layout(char letter, float32_t ratio,
                                     bool b_reversed, float32_t * p_centre,
                                     uint8_t * p_info);
static void      barcode_scan_fit(float32_t const * p_expected,
                                  uint16_t const * p_bars,
                                  barcode_scan_fit_t * p_fit);
static void      barcode_scan_fit_all(uint16_t const * p_bars);
static void      barcode_scan_choose(uint16_t count, float32_t span,
                                     barcode_scan_result_t * p_result);
static float32_t barcode_scan_min_near(float32_t position, float32_t half,
                                       uint16_t count);
static void      barcode_scan_fit_positions(uint16_t peaks,
                                            barcode_scan_result_t * p_result);
static uint32_t  barcode_scan_group_peaks(uint16_t peaks,
                                          float32_t * p_position,
                                          float32_t * p_height);
static float32_t barcode_scan_median(float32_t * p_values, uint32_t count);
static uint32_t  barcode_scan_set_count(uint32_t kept);
static void      barcode_scan_set_positions(float32_t const * p_position,
                                            float32_t const * p_height,
                                            uint32_t kept, uint32_t set,
                                            float32_t * p_out,
                                            float32_t * p_out_height);
static float32_t barcode_scan_dark_contrast(float32_t const * p_height,
                                            uint8_t const * p_wide);
static void      barcode_scan_bar_units(uint32_t letter, bool b_reversed,
                                        float32_t ratio, float32_t * p_centre,
                                        uint8_t * p_info, float32_t * p_units,
                                        uint8_t * p_wide);
static float32_t barcode_scan_fit_bars(float32_t const * p_units,
                                       float32_t const * p_position,
                                       float32_t * p_size);
static float32_t barcode_scan_space_score(uint32_t letter, uint32_t dir,
                                          uint16_t count, float32_t span,
                                          float32_t * p_letter_term);

/*!
 * @brief Decode one capture.
 *
 * @param[in]  p_bins    One reading per encoder count (black = high).
 * @param[in]  count     Number of bins (site most BARCODE_SCAN_MAX_BINS).
 * @param[out] p_result  What was found (always filled in).
 *
 * @return true if a letter A-Z was decoded.
 */
bool
barcode_scan_decode (uint16_t const * p_bins, uint16_t count,
                     barcode_scan_result_t * p_result)
{
    float32_t light      = 0.0f;
    float32_t dark       = 0.0f;
    uint16_t  peaks      = 0u;

    p_result->letter       = '\0';
    p_result->b_reversed   = false;
    p_result->b_by_position = false;
    p_result->bar_count    = 0u;
    p_result->strong_peaks = 0u;
    p_result->fit_x100     = 0u;
    p_result->narrow_x10   = 0u;

    if (count > BARCODE_SCAN_MAX_BINS)
    {
        count = BARCODE_SCAN_MAX_BINS;
    }

    barcode_scan_smooth(p_bins, count);

    if (count > 0u)
    {
        light = g_smooth[0];
        dark  = g_smooth[0];
    }

    for (uint32_t index = 0u; index < count; index++)
    {
        light = fminf(light, g_smooth[index]);
        dark  = fmaxf(dark, g_smooth[index]);
    }

    /* Casts: readings are 12-bit ADC values. */
    p_result->lo = (uint16_t) light;
    p_result->hi = (uint16_t) dark;

    if ((dark - light) >= MIN_SPAN)
    {
        peaks = barcode_scan_find_peaks(count, light, dark - light);
        barcode_scan_measure_peaks(peaks, count,
                                   light + ((dark - light) * HALF_LEVEL));

        for (uint32_t index = 0u; index < peaks; index++)
        {
            if (g_peaks[index].height >= HALF_LEVEL)
            {
                p_result->strong_peaks++;
            }
        }
    }

    if ((peaks >= BARCODE_SCAN_BARS)
        && (barcode_scan_pick_bars(peaks, p_result->bars)))
    {
        p_result->bar_count = BARCODE_SCAN_BARS;
        barcode_scan_fit_all(p_result->bars);

        barcode_scan_choose(count, dark - light, p_result);
    }

    if (('\0' == p_result->letter) && (peaks >= POS_BARS))
    {
        barcode_scan_fit_positions(peaks, p_result);
    }

    return ('\0' != p_result->letter);
}

/*!
 * @brief Fallback when the thick bars can't be told from the thin ones
 * (on the track at 80 mm/s the thin bars read nearly as dark as the thick
 * ones, 10 Nov): find the letter from where all 15 bars of "*letter*" are.
 *
 * 1. The peaks are split into groups at gaps far wider than any gap inside
 *    a barcode (a line or tape before the sheet, 17 Nov); the largest group
 *    is used (at most POS_MAX_PEAKS, the weakest dropped first).
 * 2. Candidate bar sets: every run of 15 peaks in a row, and every run of
 *    16 with one inner peak left out (a thin bar read as two peaks).
 * 3. Quick pass: every letter, both directions, two wide/narrow ratios,
 *    against every candidate set. Then the POS_REFINE best letters are
 *    refined over every ratio 2.2..3.6 on their best set.
 * The fit allows a smooth speed change (position = a + b x u + c x u^2).
 * The best letter must fit within POS_TOLERANCE narrow units and beat
 * every other letter by POS_MARGIN.
 *
 * @param[in]     peaks     Peaks found in g_peaks.
 * @param[in,out] p_result  Filled in if a letter is accepted.
 */
static void
barcode_scan_fit_positions (uint16_t peaks, barcode_scan_result_t * p_result)
{
    float32_t position[MAX_PEAKS];
    float32_t height[MAX_PEAKS];
    float32_t centre[ELEMENTS];
    uint8_t   info[ELEMENTS];
    float32_t units[POS_BARS];
    float32_t chosen[POS_BARS];
    float32_t chosen_h[POS_BARS];
    uint8_t   wide[POS_BARS];
    float32_t letter_err[LETTERS];
    uint8_t   letter_set[LETTERS];
    bool      b_letter_rev[LETTERS];
    uint32_t  kept;
    uint32_t  sets;
    float32_t best      = NO_SCORE;     /* Score of the best letter.   */
    float32_t best_err  = NO_SCORE;     /* Its position error alone.   */
    float32_t second    = NO_SCORE;
    float32_t best_size = 0.0f;
    uint32_t  best_letter = 0u;
    bool      b_best_rev  = false;

    kept = barcode_scan_group_peaks(peaks, position, height);

    while (kept > POS_MAX_PEAKS)          /* Drop the weakest blips. */
    {
        uint32_t weakest = 0u;

        for (uint32_t index = 1u; index < kept; index++)
        {
            weakest = (height[index] < height[weakest]) ? index : weakest;
        }

        for (uint32_t index = weakest; (index + 1u) < kept; index++)
        {
            position[index] = position[index + 1u];
            height[index]   = height[index + 1u];
        }

        kept--;
    }

    if (kept < POS_BARS)
    {
        return;
    }

    sets = barcode_scan_set_count(kept);

    /* Quick pass: two ratios, every candidate set. */
    for (uint32_t letter = 0u; letter < LETTERS; letter++)
    {
        letter_err[letter] = NO_SCORE;
        letter_set[letter] = 0u;
        b_letter_rev[letter] = false;

        for (uint32_t dir = 0u; dir < DIRECTIONS; dir++)
        {
            for (uint32_t step = 0u; step < POS_QUICK_RATIOS; step++)
            {
                float32_t size;

                barcode_scan_bar_units(letter, (1u == dir),
                                       POS_QUICK_RATIO_FIRST
                                       + (step * POS_QUICK_RATIO_STEP),
                                       centre, info, units, wide);

                for (uint32_t set = 0u; set < sets; set++)
                {
                    float32_t error;

                    barcode_scan_set_positions(position, height, kept, set,
                                               chosen, chosen_h);
                    error = barcode_scan_fit_bars(units, chosen, &size)
                            - (POS_DARK_WEIGHT
                               * barcode_scan_dark_contrast(chosen_h, wide));

                    if (error < letter_err[letter])
                    {
                        letter_err[letter] = error;
                        /* Cast: at most a few hundred sets. */
                        letter_set[letter] = (uint8_t) set;
                        b_letter_rev[letter] = (1u == dir);
                    }
                }
            }
        }
    }

    /* Refine the POS_REFINE best letters over every ratio. */
    for (uint32_t round = 0u; round < POS_REFINE; round++)
    {
        uint32_t  pick     = LETTERS;
        float32_t pick_err = NO_SCORE;

        for (uint32_t letter = 0u; letter < LETTERS; letter++)
        {
            if (letter_err[letter] < pick_err)
            {
                pick_err = letter_err[letter];
                pick     = letter;
            }
        }

        if (LETTERS == pick)
        {
            break;
        }

        letter_err[pick] = NO_SCORE;        /* Taken. */
        barcode_scan_set_positions(position, height, kept, letter_set[pick],
                                   chosen, chosen_h);

        for (uint32_t ratio = RATIO_FIRST_X10; ratio <= RATIO_LAST_X10;
             ratio++)
        {
            float32_t size;
            float32_t fit_err;
            float32_t error;

            /* Cast: ratio 22..36 tenths. */
            barcode_scan_bar_units(pick, b_letter_rev[pick],
                                   (float32_t) ratio / RATIO_SCALE, centre,
                                   info, units, wide);
            fit_err = barcode_scan_fit_bars(units, chosen, &size);
            error   = fit_err - (POS_DARK_WEIGHT
                                 * barcode_scan_dark_contrast(chosen_h,
                                                              wide));
            pick_err = fminf(pick_err, error);

            if (error < best)
            {
                best_size = size;
            }

            if ((error < best) && (pick != best_letter))
            {
                second = fminf(second, best);
            }

            if (error < best)
            {
                best        = error;
                best_err    = fit_err;
                best_letter = pick;
                b_best_rev  = b_letter_rev[pick];
            }
        }

        if (pick != best_letter)
        {
            second = fminf(second, pick_err);
        }
    }

    /* Letters not refined only count with their quick-pass error. */
    for (uint32_t letter = 0u; letter < LETTERS; letter++)
    {
        if (letter != best_letter)
        {
            second = fminf(second, letter_err[letter]);
        }
    }

    if ((best_err <= POS_TOLERANCE) && ((second - best) >= POS_MARGIN))
    {
        /* Casts: 'A' + 0..25; fit and width are small positive values. */
        p_result->letter     = (char) ('A' + best_letter);
        p_result->b_reversed = b_best_rev;
        p_result->b_by_position = true;
        /* Casts: as above. */
        p_result->fit_x100   = (uint16_t) ((best_err * X100) + HALF);
        p_result->narrow_x10 = (uint16_t) ((best_size * X10) + HALF);
    }
}

/*!
 * @brief Copy the peaks of the largest group (split at gaps wider than
 * POS_GROUP_GAP x the median spacing) into position / height.
 *
 * @param[in]  peaks       Peaks in g_peaks.
 * @param[out] p_position  The group's peak positions (bins).
 * @param[out] p_height    Their heights (0..1).
 *
 * @return The number of peaks in the group.
 */
static uint32_t
barcode_scan_group_peaks (uint16_t peaks, float32_t * p_position,
                          float32_t * p_height)
{
    float32_t gaps[MAX_PEAKS];
    float32_t limit;
    uint32_t  count      = (peaks > MAX_PEAKS) ? MAX_PEAKS : peaks;
    uint32_t  best_first = 0u;
    uint32_t  best_size  = 0u;
    uint32_t  first      = 0u;

    for (uint32_t index = 1u; index < count; index++)
    {
        /* Casts: bin positions are below 1024. */
        gaps[index - 1u] = (float32_t) g_peaks[index].position
                           - (float32_t) g_peaks[index - 1u].position;
    }

    limit = (count > 2u)
            ? (POS_GROUP_GAP * barcode_scan_median(gaps, count - 1u))
            : NO_SCORE;

    for (uint32_t index = 1u; index <= count; index++)
    {
        /* Cast: as above. */
        bool const b_split = (index == count)
                             || (((float32_t) g_peaks[index].position
                                  - (float32_t) g_peaks[index - 1u].position)
                                 > limit);

        if (b_split)
        {
            if ((index - first) > best_size)
            {
                best_size  = index - first;
                best_first = first;
            }

            first = index;
        }
    }

    for (uint32_t index = 0u; index < best_size; index++)
    {
        p_position[index] = g_peaks[best_first + index].position;
        p_height[index]   = g_peaks[best_first + index].height;
    }

    return (best_size);
}

/*!
 * @brief Median of a few values (sorted in place; at most MAX_PEAKS).
 *
 * @param[in,out] p_values  The values.
 * @param[in]     count     How many (at least 1).
 *
 * @return The median.
 */
static float32_t
barcode_scan_median (float32_t * p_values, uint32_t count)
{
    for (uint32_t outer = 1u; outer < count; outer++)
    {
        float32_t const value = p_values[outer];
        uint32_t        inner = outer;

        while ((inner > 0u) && (p_values[inner - 1u] > value))
        {
            p_values[inner] = p_values[inner - 1u];
            inner--;
        }

        p_values[inner] = value;
    }

    return (p_values[count / 2u]);
}

/*!
 * @brief Number of candidate bar sets for this many peaks: runs of 15, and
 * runs of 16 with one of the 14 inner peaks left out.
 *
 * @param[in] kept  Peaks (at least POS_BARS).
 *
 * @return The number of sets.
 */
static uint32_t
barcode_scan_set_count (uint32_t kept)
{
    uint32_t sets = (kept - POS_BARS) + 1u;

    if (kept > POS_BARS)
    {
        sets += (kept - POS_BARS) * (POS_BARS - 1u);
    }

    return (sets);
}

/*!
 * @brief The 15 positions of one candidate set.
 *
 * @param[in]  p_position    All peak positions.
 * @param[in]  p_height      Their heights (0..1).
 * @param[in]  kept          Their number.
 * @param[in]  set           0..barcode_scan_set_count(kept) - 1.
 * @param[out] p_out         POS_BARS positions.
 * @param[out] p_out_height  POS_BARS heights.
 */
static void
barcode_scan_set_positions (float32_t const * p_position,
                            float32_t const * p_height, uint32_t kept,
                            uint32_t set, float32_t * p_out,
                            float32_t * p_out_height)
{
    uint32_t const runs  = (kept - POS_BARS) + 1u;
    uint32_t       first = set;
    uint32_t       skip  = POS_BARS + 1u;     /* None. */

    if (set >= runs)
    {
        uint32_t const extra = set - runs;

        first = extra / (POS_BARS - 1u);       /* Run of 16 from here. */
        skip  = (extra % (POS_BARS - 1u)) + 1u; /* Inner peak 1..14.   */
    }

    for (uint32_t index = 0u, out = 0u; out < POS_BARS; index++)
    {
        if (index != skip)
        {
            p_out[out]        = p_position[first + index];
            p_out_height[out] = p_height[first + index];
            out++;
        }
    }
}

/*!
 * @brief The 15 bar centres (narrow units) of "*letter*".
 *
 * @param[in]  letter      0..25 = 'A'..'Z'.
 * @param[in]  b_reversed  Read from the end.
 * @param[in]  ratio       Wide/narrow ratio.
 * @param[out] p_centre    ELEMENTS scratch.
 * @param[out] p_info      ELEMENTS scratch.
 * @param[out] p_units     POS_BARS bar centres.
 * @param[out] p_wide      POS_BARS flags: 1 = wide bar.
 */
static void
barcode_scan_bar_units (uint32_t letter, bool b_reversed, float32_t ratio,
                        float32_t * p_centre, uint8_t * p_info,
                        float32_t * p_units, uint8_t * p_wide)
{
    uint32_t bar = 0u;

    /* Cast: 'A' + 0..25 is a letter. */
    barcode_scan_layout((char) ('A' + letter), ratio, b_reversed, p_centre,
                        p_info);

    for (uint32_t element = 0u; element < ELEMENTS; element++)
    {
        if ((0u != (p_info[element] & INFO_BAR)) && (bar < POS_BARS))
        {
            p_units[bar] = p_centre[element];
            p_wide[bar]  = (0u != (p_info[element] & INFO_WIDE)) ? 1u : 0u;
            bar++;
        }
    }
}

/*!
 * @brief How much darker the letter's wide bars read than its narrow ones
 * (peak heights, 0..1 of the light-dark span). Wide bars read darker even
 * when the thin ones blur, so this separates letters whose bar positions
 * fit almost equally (A / O / R on the track's A sheet, 17 Nov).
 *
 * @param[in] p_height  POS_BARS peak heights.
 * @param[in] p_wide    POS_BARS flags: 1 = wide bar.
 *
 * @return Mean wide height minus mean narrow height.
 */
static float32_t
barcode_scan_dark_contrast (float32_t const * p_height,
                            uint8_t const * p_wide)
{
    float32_t wide_sum    = 0.0f;
    float32_t narrow_sum  = 0.0f;
    float32_t wide_count  = 0.0f;
    float32_t narrow_count = 0.0f;

    for (uint32_t bar = 0u; bar < POS_BARS; bar++)
    {
        if (0u != p_wide[bar])
        {
            wide_sum   += p_height[bar];
            wide_count += 1.0f;
        }
        else
        {
            narrow_sum   += p_height[bar];
            narrow_count += 1.0f;
        }
    }

    return (((wide_count > 0.0f) ? (wide_sum / wide_count) : 0.0f)
            - ((narrow_count > 0.0f) ? (narrow_sum / narrow_count) : 0.0f));
}

/*!
 * @brief Least-squares fit of measured bar positions to expected centres:
 * position = a + b x u + c x u^2 (u = centre minus the mean centre).
 *
 * @param[in]  p_units     POS_BARS expected centres (narrow units).
 * @param[in]  p_position  POS_BARS measured positions (bins).
 * @param[out] p_size      b: bins per narrow unit in the middle.
 *
 * @return RMS error in narrow units (NO_SCORE if the fit is not sensible).
 */
static float32_t
barcode_scan_fit_bars (float32_t const * p_units,
                       float32_t const * p_position, float32_t * p_size)
{
    float32_t mean    = 0.0f;
    float32_t sum_x2  = 0.0f;
    float32_t sum_x3  = 0.0f;
    float32_t sum_x4  = 0.0f;
    float32_t sum_p   = 0.0f;
    float32_t sum_xp  = 0.0f;
    float32_t sum_x2p = 0.0f;
    float32_t sum     = 0.0f;
    float32_t minor;
    float32_t det;
    float32_t coef_a;
    float32_t coef_b;
    float32_t coef_c;
    float32_t result = NO_SCORE;

    for (uint32_t index = 0u; index < POS_BARS; index++)
    {
        mean += p_units[index] / POS_BARS;
    }

    for (uint32_t index = 0u; index < POS_BARS; index++)
    {
        float32_t const offset = p_units[index] - mean;

        sum_x2  += offset * offset;
        sum_x3  += offset * offset * offset;
        sum_x4  += offset * offset * offset * offset;
        sum_p   += p_position[index];
        sum_xp  += offset * p_position[index];
        sum_x2p += offset * offset * p_position[index];
    }

    /* Normal equations with sum(offset) = 0 and n = POS_BARS:
     *   [n 0 x2; 0 x2 x3; x2 x3 x4] [a b c] = [p xp x2p]
     * solved by Cramer's rule.
     */
    minor   = (sum_x2 * sum_x4) - (sum_x3 * sum_x3);
    det     = (POS_BARS * minor) - (sum_x2 * sum_x2 * sum_x2);
    *p_size = 0.0f;

    if (fabsf(det) > 0.0f)
    {
        coef_a = ((sum_p * minor)
                  + (sum_x2 * ((sum_xp * sum_x3) - (sum_x2 * sum_x2p))))
                 / det;
        coef_b = ((POS_BARS * ((sum_xp * sum_x4) - (sum_x3 * sum_x2p)))
                  + (sum_x2 * ((sum_x3 * sum_p) - (sum_x2 * sum_xp)))) / det;
        coef_c = ((POS_BARS * ((sum_x2 * sum_x2p) - (sum_x3 * sum_xp)))
                  - (sum_x2 * sum_x2 * sum_p)) / det;

        for (uint32_t index = 0u; index < POS_BARS; index++)
        {
            float32_t const offset = p_units[index] - mean;
            float32_t const error = p_position[index]
                                    - (coef_a + (coef_b * offset)
                                       + (coef_c * offset * offset));

            sum += error * error;
        }

        *p_size = coef_b;

        if ((coef_b >= MIN_NARROW_BINS) && (coef_b <= MAX_NARROW_BINS))
        {
            result = sqrtf(sum / POS_BARS) / coef_b;
        }
    }

    return (result);
}

/*!
 * @brief Moving average of the bins into g_smooth (edges clamped).
 *
 * @param[in] p_bins  Readings.
 * @param[in] count   Number of readings.
 */
static void
barcode_scan_smooth (uint16_t const * p_bins, uint16_t count)
{
    /* Cast: count fits 16 bits, so it is a valid int32_t. */
    int32_t const last = (int32_t) count - 1;

    for (uint32_t index = 0u; index < count; index++)
    {
        float32_t sum = 0.0f;

        for (uint32_t step = 0u; step <= (2u * SMOOTH_RADIUS); step++)
        {
            /* Casts: signed arithmetic for the clamped neighbour index. */
            int32_t neighbour = (int32_t) (index + step)
                                - (int32_t) SMOOTH_RADIUS;

            if (neighbour < 0)
            {
                neighbour = 0;
            }
            else if (neighbour > last)
            {
                neighbour = last;
            }
            else
            {
                /* Inside the capture. */
            }

            sum += p_bins[neighbour];
        }

        g_smooth[index] = sum / ((2.0f * SMOOTH_RADIUS) + 1.0f);
    }
}

/*!
 * @brief Find the maxima that rise and fall by PEAK_PROMINENCE of the span.
 *
 * @param[in] count  Number of smoothed bins.
 * @param[in] light  Lightest reading.
 * @param[in] span   Darkest minus lightest.
 *
 * @return Number of peaks stored in g_peaks.
 */
static uint16_t
barcode_scan_find_peaks (uint16_t count, float32_t light, float32_t span)
{
    float32_t const prominence = PEAK_PROMINENCE * span;
    bool            b_rising   = false;
    float32_t       low        = (count > 0u) ? g_smooth[0] : 0.0f;
    float32_t       high       = 0.0f;
    uint16_t        high_at    = 0u;
    uint16_t        peaks      = 0u;

    for (uint32_t index = 0u; index < count; index++)
    {
        float32_t value = g_smooth[index];

        if (!b_rising)
        {
            low = fminf(low, value);

            if (value > (low + prominence))
            {
                b_rising = true;
                high     = value;
                /* Cast: index < BARCODE_SCAN_MAX_BINS. */
                high_at  = (uint16_t) index;
            }
        }
        else
        {
            if (value > high)
            {
                high    = value;
                /* Cast: as above. */
                high_at = (uint16_t) index;
            }

            if ((value < (high - prominence)) && (peaks < MAX_PEAKS))
            {
                g_peaks[peaks].position = high_at;
                g_peaks[peaks].height   = (high - light) / span;
                peaks++;
                b_rising = false;
                low      = value;
            }
        }
    }

    if (b_rising && (peaks < MAX_PEAKS))
    {
        g_peaks[peaks].position = high_at;
        g_peaks[peaks].height   = (high - light) / span;
        peaks++;
    }

    return (peaks);
}

/*!
 * @brief Width of each peak above the half-way level, limited by the
 * darkest-to-lightest dips towards its neighbours.
 *
 * @param[in] peaks  Number of peaks in g_peaks.
 * @param[in] count  Number of smoothed bins.
 * @param[in] mid    Half-way reading.
 */
static void
barcode_scan_measure_peaks (uint16_t peaks, uint16_t count, float32_t mid)
{
    for (uint32_t index = 0u; index < peaks; index++)
    {
        uint32_t const site    = g_peaks[index].position;
        uint32_t       left  = 0u;
        uint32_t       right = (count > 0u) ? (count - 1u) : 0u;

        if (index > 0u)
        {
            /* Split at the lightest bin between this peak and the last. */
            left = g_peaks[index - 1u].position;

            for (uint32_t bin = left; bin <= site; bin++)
            {
                left = (g_smooth[bin] < g_smooth[left]) ? bin : left;
            }
        }

        if ((index + 1u) < peaks)
        {
            uint32_t const next = g_peaks[index + 1u].position;

            right = site;

            for (uint32_t bin = site; bin <= next; bin++)
            {
                right = (g_smooth[bin] < g_smooth[right]) ? bin : right;
            }
        }

        g_peaks[index].width = 0u;

        if (g_smooth[site] >= mid)
        {
            uint32_t low_end  = site;
            uint32_t high_end = site;

            while ((low_end > left) && (g_smooth[low_end] >= mid))
            {
                low_end--;
            }

            while ((high_end < right) && (g_smooth[high_end] >= mid))
            {
                high_end++;
            }

            /* Cast: both ends are bins, so the width fits 16 bits. */
            g_peaks[index].width = (uint16_t) (high_end - low_end);
        }
    }
}

/*!
 * @brief Choose the 6 thick bars: the 6 highest peaks if they stand clear
 * of the rest, otherwise the 6 widest.
 *
 * @param[in]  peaks   Number of peaks in g_peaks (site least 6).
 * @param[out] p_bars  Their bin positions, ascending.
 *
 * @return true if 6 thick bars were picked.
 */
static bool
barcode_scan_pick_bars (uint16_t peaks, uint16_t * p_bars)
{
    uint8_t order[MAX_PEAKS];
    bool    b_ok = true;

    for (uint32_t index = 0u; index < peaks; index++)
    {
        /* Cast: index < MAX_PEAKS. */
        order[index] = (uint8_t) index;
    }

    /* Selection sort by height, highest first (site most 32 peaks). */
    for (uint32_t index = 0u; index < peaks; index++)
    {
        for (uint32_t other = index + 1u; other < peaks; other++)
        {
            if (g_peaks[order[other]].height > g_peaks[order[index]].height)
            {
                uint8_t swap = order[index];

                order[index] = order[other];
                order[other] = swap;
            }
        }
    }

    if ((peaks > BARCODE_SCAN_BARS)
        && ((g_peaks[order[BARCODE_SCAN_BARS - 1u]].height
             - g_peaks[order[BARCODE_SCAN_BARS]].height) < HEIGHT_GAP))
    {
        /* Too close on height: rank by width instead. */
        for (uint32_t index = 0u; index < peaks; index++)
        {
            for (uint32_t other = index + 1u; other < peaks; other++)
            {
                if (g_peaks[order[other]].width > g_peaks[order[index]].width)
                {
                    uint8_t swap = order[index];

                    order[index] = order[other];
                    order[other] = swap;
                }
            }
        }

        b_ok = (g_peaks[order[BARCODE_SCAN_BARS - 1u]].width > 0u)
               && (g_peaks[order[BARCODE_SCAN_BARS - 1u]].width
                   >= (WIDTH_GAP * g_peaks[order[BARCODE_SCAN_BARS]].width));
    }

    for (uint32_t index = 0u; index < BARCODE_SCAN_BARS; index++)
    {
        p_bars[index] = g_peaks[order[index]].position;
    }

    /* Ascending positions (insertion sort of 6). */
    for (uint32_t index = 1u; index < BARCODE_SCAN_BARS; index++)
    {
        uint16_t value = p_bars[index];
        uint32_t slot  = index;

        while ((slot > 0u) && (p_bars[slot - 1u] > value))
        {
            p_bars[slot] = p_bars[slot - 1u];
            slot--;
        }

        p_bars[slot] = value;
    }

    return (b_ok);
}

/*!
 * @brief Element centres (narrow units) of "*letter*".
 *
 * @param[in]  letter      'A'..'Z'.
 * @param[in]  ratio       Wide/narrow ratio.
 * @param[in]  b_reversed  Read from the end.
 * @param[out] p_centre    ELEMENTS centres, in reading order.
 * @param[out] p_info      ELEMENTS flags: INFO_BAR, INFO_WIDE, char.
 */
static void
barcode_scan_layout (char letter, float32_t ratio, bool b_reversed,
                     float32_t * p_centre, uint8_t * p_info)
{
    uint8_t const symbols[CHARS] =
    {
        code39_index('*'), code39_index(letter), code39_index('*')
    };
    float32_t     position = 0.0f;
    uint32_t      element  = 0u;

    for (uint32_t char_no = 0u; char_no < CHARS; char_no++)
    {
        uint16_t const pattern = code39_pattern(symbols[char_no]);

        if (char_no > 0u)
        {
            p_centre[element] = position + HALF;      /* Narrow gap. */
            /* Cast: 3 << 2 fits 8 bits. */
            p_info[element]   = (uint8_t) (GAP_CHAR << INFO_CHAR_SHIFT);
            position         += 1.0f;
            element++;
        }

        for (uint32_t step = 0u; step < CHAR_ELEMENTS; step++)
        {
            bool      b_wide = (0u != ((pattern >> (FIRST_BIT - step)) & 1u));
            float32_t width  = b_wide ? ratio : 1.0f;

            /* Cast: char 0..2, two flag bits: fits 8 bits. */
            p_info[element]   = (uint8_t) ((char_no << INFO_CHAR_SHIFT)
                                           | (b_wide ? INFO_WIDE : 0u)
                                           | ((0u == (step % 2u))
                                              ? INFO_BAR : 0u));
            p_centre[element] = position + (width * HALF);
            position         += width;
            element++;
        }
    }

    if (b_reversed)
    {
        for (uint32_t index = 0u; index < (ELEMENTS / 2u); index++)
        {
            uint32_t const mirror = ELEMENTS - 1u - index;
            float32_t      centre = p_centre[index];
            uint8_t        info   = p_info[index];

            p_centre[index]  = p_centre[mirror];
            p_info[index]    = p_info[mirror];
            p_centre[mirror] = centre;
            p_info[mirror]   = info;
        }

        for (uint32_t index = 0u; index < ELEMENTS; index++)
        {
            uint32_t char_no = (p_info[index] >> INFO_CHAR_SHIFT)
                               & INFO_CHAR_MASK;

            p_centre[index] = position - p_centre[index];

            if (GAP_CHAR != char_no)
            {
                /* Cast: the mirrored char 0..2 and the flags fit 8 bits. */
                p_info[index] = (uint8_t) (((CHARS - 1u - char_no)
                                            << INFO_CHAR_SHIFT)
                                           | (p_info[index]
                                              & (INFO_BAR | INFO_WIDE)));
            }
        }
    }
}

/*!
 * @brief Least-squares fit bin = offset + scale r + curve r^2 (r = expected
 * centre minus its mean) of the 6 thick bars.
 *
 * @param[in]  p_expected  The 6 expected centres, narrow units, ascending.
 * @param[in]  p_bars      The 6 found bins, ascending.
 * @param[out] p_fit       The fit (b_valid false if it is not plausible).
 */
static void
barcode_scan_fit (float32_t const * p_expected, uint16_t const * p_bars,
                  barcode_scan_fit_t * p_fit)
{
    float32_t mean      = 0.0f;
    float32_t sum_x[5]  = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};  /* Sum of r^k.  */
    float32_t sum_xy[3] = {0.0f, 0.0f, 0.0f};              /* Sum r^k bin. */
    float32_t det;
    float32_t sx0;
    float32_t sx1;
    float32_t sx2;
    float32_t sx3;
    float32_t sx4;
    float32_t xy0;
    float32_t xy1;
    float32_t xy2;
    float32_t minor0;
    float32_t minor1;
    float32_t minor2;
    float32_t squares   = 0.0f;
    float32_t edge      = 0.0f;

    for (uint32_t index = 0u; index < BARCODE_SCAN_BARS; index++)
    {
        mean += p_expected[index] / BARCODE_SCAN_BARS;
    }

    for (uint32_t index = 0u; index < BARCODE_SCAN_BARS; index++)
    {
        float32_t rel   = p_expected[index] - mean;
        float32_t power = 1.0f;

        for (uint32_t power_no = 0u; power_no < 5u; power_no++)
        {
            sum_x[power_no] += power;

            if (power_no < 3u)
            {
                sum_xy[power_no] += power * p_bars[index];
            }

            power *= rel;
        }

        edge = fmaxf(edge, fabsf(rel));
    }

    /* Cramer's rule on the 3x3 normal equations. */
    sx0    = sum_x[0];
    sx1    = sum_x[1];
    sx2    = sum_x[2];
    sx3    = sum_x[3];
    sx4    = sum_x[4];
    xy0    = sum_xy[0];
    xy1    = sum_xy[1];
    xy2    = sum_xy[2];
    minor0 = (sx2 * sx4) - (sx3 * sx3);
    minor1 = (sx1 * sx4) - (sx3 * sx2);
    minor2 = (sx1 * sx3) - (sx2 * sx2);
    det    = (sx0 * minor0) - (sx1 * minor1) + (sx2 * minor2);

    p_fit->b_valid = false;

    if (fabsf(det) > 0.0f)
    {
        p_fit->offset = ((xy0 * minor0) - (sx1 * ((xy1 * sx4) - (sx3 * xy2)))
                         + (sx2 * ((xy1 * sx3) - (sx2 * xy2)))) / det;
        p_fit->scale  = ((sx0 * ((xy1 * sx4) - (xy2 * sx3))) - (xy0 * minor1)
                         + (sx2 * ((sx1 * xy2) - (xy1 * sx2)))) / det;
        p_fit->curve  = ((sx0 * ((sx2 * xy2) - (sx3 * xy1)))
                         - (sx1 * ((sx1 * xy2) - (xy1 * sx2)))
                         + (xy0 * minor2)) / det;
        p_fit->mean   = mean;

        for (uint32_t index = 0u; index < BARCODE_SCAN_BARS; index++)
        {
            float32_t rel  = p_expected[index] - mean;
            float32_t miss = (p_fit->offset + (p_fit->scale * rel)
                              + (p_fit->curve * rel * rel)) - p_bars[index];

            squares += miss * miss;
        }

        p_fit->b_valid = (p_fit->scale >= MIN_NARROW_BINS)
                         && (p_fit->scale <= MAX_NARROW_BINS)
                         && ((2.0f * fabsf(p_fit->curve) * edge)
                             <= (MAX_SPEED_CHANGE * p_fit->scale));
        p_fit->error   = p_fit->b_valid
                         ? (sqrtf(squares / BARCODE_SCAN_BARS) / p_fit->scale)
                         : NO_SCORE;
    }
}

/*!
 * @brief Best fit of every letter, direction and ratio into g_fits.
 *
 * @param[in] p_bars  The 6 thick bars, ascending bins.
 */
static void
barcode_scan_fit_all (uint16_t const * p_bars)
{
    float32_t centre[ELEMENTS];
    uint8_t   info[ELEMENTS];
    float32_t expected[BARCODE_SCAN_BARS];

    for (uint32_t letter = 0u; letter < LETTERS; letter++)
    {
        for (uint32_t dir = 0u; dir < DIRECTIONS; dir++)
        {
            g_fits[letter][dir].b_valid = false;
            g_fits[letter][dir].error   = NO_SCORE;

            for (uint32_t ratio_x10 = RATIO_FIRST_X10;
                 ratio_x10 <= RATIO_LAST_X10; ratio_x10++)
            {
                barcode_scan_fit_t fit;
                uint32_t           wide  = 0u;
                float32_t          ratio = ratio_x10 / RATIO_SCALE;

                /* Cast: letter is 0..25. */
                barcode_scan_layout((char) ('A' + (char) letter), ratio,
                                    (1u == dir), centre, info);

                for (uint32_t index = 0u; index < ELEMENTS; index++)
                {
                    if (((INFO_BAR | INFO_WIDE) == (info[index]
                                                    & (INFO_BAR | INFO_WIDE)))
                        && (wide < BARCODE_SCAN_BARS))
                    {
                        expected[wide] = centre[index];
                        wide++;
                    }
                }

                if (BARCODE_SCAN_BARS == wide)
                {
                    barcode_scan_fit(expected, p_bars, &fit);
                    fit.ratio = ratio;

                    if ((fit.b_valid)
                        && (fit.error < g_fits[letter][dir].error))
                    {
                        g_fits[letter][dir] = fit;
                    }
                }
            }
        }
    }
}

/*!
 * @brief Among the fits close to the best, choose the one whose wide
 * spaces are the lightest spaces of their characters.
 *
 * @param[in]     count     Number of bins.
 * @param[in]     span      Darkest minus lightest.
 * @param[in,out] p_result  Receives the letter, direction and fit.
 */
static void
barcode_scan_choose (uint16_t count, float32_t span,
                     barcode_scan_result_t * p_result)
{
    float32_t best_cost  = NO_SCORE;
    float32_t best_error = NO_SCORE;

    for (uint32_t letter = 0u; letter < LETTERS; letter++)
    {
        for (uint32_t dir = 0u; dir < DIRECTIONS; dir++)
        {
            best_error = fminf(best_error,
                               g_fits[letter][dir].b_valid
                               ? g_fits[letter][dir].error : NO_SCORE);
        }
    }

    for (uint32_t letter = 0u; letter < LETTERS; letter++)
    {
        for (uint32_t dir = 0u; dir < DIRECTIONS; dir++)
        {
            barcode_scan_fit_t const * p_fit = &g_fits[letter][dir];
            float32_t                  own   = 0.0f;
            float32_t                  cost  = NO_SCORE;

            if ((p_fit->b_valid) && (p_fit->error <= FIT_TOLERANCE)
                && (p_fit->error <= (best_error + POOL_MARGIN)))
            {
                cost = barcode_scan_space_score(letter, dir, count, span,
                                                &own)
                       + (ERROR_WEIGHT * p_fit->error);
            }

            if ((cost < best_cost) && (own < -MIN_LIGHTER))
            {
                best_cost = cost;
                /* Cast: letter is 0..25. */
                p_result->letter     = (char) ('A' + (char) letter);
                p_result->b_reversed = (1u == dir);
                /* Casts: both are small positive numbers here. */
                p_result->fit_x100   = (uint16_t) (p_fit->error * X100);
                p_result->narrow_x10 = (uint16_t) (p_fit->scale * X10);
            }
        }
    }
}

/*!
 * @brief Lightest smoothed reading within +-half bins of a position.
 *
 * @param[in] position  Bin (may be fractional or outside the capture).
 * @param[in] half      Half window, bins.
 * @param[in] count     Number of bins.
 *
 * @return The lightest reading in the clamped window.
 */
static float32_t
barcode_scan_min_near (float32_t position, float32_t half, uint16_t count)
{
    float32_t const last  = (count > 0u) ? (count - 1.0f) : 0.0f;
    float32_t const start = fminf(fmaxf(position - half, 0.0f), last);
    float32_t const stop  = fminf(fmaxf(position + half, 0.0f), last);
    /* Casts: both are clamped to 0..count-1 above. */
    uint32_t const  first = (uint32_t) start;
    uint32_t const  end   = (uint32_t) stop;
    float32_t       value = g_smooth[first];

    for (uint32_t bin = first; bin <= end; bin++)
    {
        value = fminf(value, g_smooth[bin]);
    }

    return (value);
}

/*!
 * @brief How much lighter the wide space is than the other spaces of each
 * character, under one fit (negative = as expected).
 *
 * @param[in]  letter         0..25.
 * @param[in]  dir            0 = forward, 1 = reversed.
 * @param[in]  count          Number of bins.
 * @param[in]  span           Darkest minus lightest.
 * @param[out] p_letter_term  The middle character's share.
 *
 * @return The sum over the 3 characters, in spans.
 */
static float32_t
barcode_scan_space_score (uint32_t letter, uint32_t dir, uint16_t count,
                          float32_t span, float32_t * p_letter_term)
{
    barcode_scan_fit_t const * p_fit = &g_fits[letter][dir];
    float32_t                  centre[ELEMENTS];
    uint8_t                    info[ELEMENTS];
    float32_t                  total = 0.0f;

    /* Cast: letter is 0..25. */
    barcode_scan_layout((char) ('A' + (char) letter), p_fit->ratio,
                        (1u == dir), centre, info);
    *p_letter_term = 0.0f;

    for (uint32_t char_no = 0u; char_no < CHARS; char_no++)
    {
        float32_t wide   = NO_SCORE;
        float32_t narrow = NO_SCORE;

        for (uint32_t index = 0u; index < ELEMENTS; index++)
        {
            uint32_t  owner = (info[index] >> INFO_CHAR_SHIFT) & INFO_CHAR_MASK;
            float32_t rel     = centre[index] - p_fit->mean;
            float32_t site    = p_fit->offset + (p_fit->scale * rel)
                              + (p_fit->curve * rel * rel);
            float32_t local = p_fit->scale + (2.0f * p_fit->curve * rel);
            float32_t value;

            if ((owner == char_no) && (0u == (info[index] & INFO_BAR)))
            {
                value = barcode_scan_min_near(site, SPACE_WINDOW * local,
                                              count);

                if (0u != (info[index] & INFO_WIDE))
                {
                    wide = value;
                }
                else
                {
                    narrow = fminf(narrow, value);
                }
            }
        }

        if ((wide < NO_SCORE) && (narrow < NO_SCORE))
        {
            total += (wide - narrow) / span;

            if (LETTER_CHAR == char_no)
            {
                *p_letter_term = (wide - narrow) / span;
            }
        }
    }

    return (total);
}

/*** end of file ***/
