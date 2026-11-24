/** @file barcode.c
 *
 * @brief Buddy 3: barcode capture task (analog sensor, binned by encoder
 * count), decoding and the letter -> command table.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "barcode.h"
#include "FreeRTOS.h"
#include "task.h"
#include "barcode_scan.h"
#include "code39.h"
#include "config.h"
#include "controller.h"
#include "line.h"
#include "motion.h"
#include "platform.h"

#define HISTORY            256u    /* Readings kept from before a trigger. */
#define PRE_BINS           128u    /* 40 mm kept before the first dark;    */
                                   /* 285 mm after it (a large print is    */
                                   /* 300 mm with its margins).            */
#define BASELINE_SHIFT     4u      /* White level kept x16.                */
#define BASELINE_UP        6u      /* Rises 1/64 per sample...             */
#define BASELINE_DOWN      3u      /* ...falls 1/8 per sample.             */
#define HITS_MAX           0xFFFFu
#define MIN_SAVED_PEAKS    2u      /* Keep captures with 2+ dark peaks.    */
#define POST_WAIT_MS       5000u   /* Longest wait to hand over a result.  */
#define TIME_BIN_SAMPLES   6u      /* Fallback: one bin per 12 ms (12 s).  */
#define MIN_MOVED_COUNTS   20      /* Less = the wheels did not turn.      */
#define BARCODE_STACK_WORDS 1024u
#define RAW_MAX            2048u   /* Raw samples kept: 4 s at 2 ms.       */
#define FIRST_LETTER       'A'

/* One reading from before a trigger. */
typedef struct
{
    int32_t  position;            /* Encoder count.     */
    int32_t  left;                /* Wheel counts.      */
    int32_t  right;
    uint16_t value;               /* ADC reading.       */
} barcode_sample_t;

/* What each letter A..Z does (NAV_NONE = read and reported, no action).
 * Starts as config.h; the examiner's list is set from the dashboard
 * (tools/live.py key k) through barcode_set_letters(). Each entry is one
 * byte, so the barcode task never sees half of one written.
 */
static volatile uint8_t g_letter_action[BARCODE_LETTER_COUNT] =
{
    [BARCODE_LETTER_LEFT - FIRST_LETTER]     = NAV_LEFT,
    [BARCODE_LETTER_RIGHT - FIRST_LETTER]    = NAV_RIGHT,
    [BARCODE_LETTER_STRAIGHT - FIRST_LETTER] = NAV_STRAIGHT,
    [BARCODE_LETTER_UTURN - FIRST_LETTER]    = NAV_UTURN
};

/* The action codes used on the wire, indexed by packed_nav_cmd_t. */
static char const g_action_codes[] = "-LRSU";
#define ACTION_CODES (sizeof(g_action_codes) - 1u)


static volatile bool  gb_busy;
static volatile bool  gb_cancel;    /* Drop the capture in progress. */
static volatile bool  gb_dark_now;  /* Sensor sees dark (LED check).  */

/* Capture state: only the barcode task uses these. */
static uint32_t         g_sums[BARCODE_SCAN_MAX_BINS];
static uint16_t         g_hits[BARCODE_SCAN_MAX_BINS];
static uint16_t         g_bins[BARCODE_SCAN_MAX_BINS];
static barcode_sample_t g_history[HISTORY];
static uint32_t         g_history_next;
static uint32_t         g_history_count;
static int32_t          g_origin;     /* Encoder count of bin 0. */
static uint32_t         g_time_sums[BARCODE_SCAN_MAX_BINS];
static uint32_t         g_samples;    /* Readings in this capture.  */
static int32_t          g_lowest;     /* Encoder range seen.        */
static int32_t          g_highest;
static bool             gb_by_time;   /* Last capture used time.    */

/* The last capture, for the USB console ('b', 'd'). Written by the barcode
 * task, read by the console task: both copy it in a critical section.
 */
static uint16_t              g_last_bins[BARCODE_SCAN_MAX_BINS];
static uint16_t              g_last_count;
static barcode_scan_result_t g_last_scan;
static uint32_t              g_last_result;
static bool                  gb_last_by_time;
static volatile uint8_t      g_last_number;   /* +1 per saved capture. */

/* The raw samples of a capture, with each wheel's movement, so the PC can
 * check the sensor-offset correction (tools/live.py). Written by the
 * barcode task while not locked; once a capture is kept it is locked until
 * telemetry has sent it (barcode_raw_release), so the reader needs no copy.
 */
static packed_barcode_raw_t g_raw[RAW_MAX];
static uint16_t             g_raw_count;
static int32_t              g_raw_left;      /* Counts at the last sample. */
static int32_t              g_raw_right;
static volatile bool        gb_raw_locked;
static volatile uint8_t     g_raw_number;    /* Capture it belongs to.     */

static void     barcode_task(void * p_arg);
static void     barcode_start_capture(int32_t position);
static void     barcode_remember(int32_t position, int32_t value,
                                 int32_t left, int32_t right);
static void     barcode_add(int32_t position, int32_t value);
static void     barcode_raw_add(int32_t value, int32_t left, int32_t right);
static uint16_t barcode_build_bins(void);
static uint16_t barcode_build_distance_bins(void);
static void     barcode_finish_capture(void);
static void     barcode_save_last(uint16_t count,
                                  barcode_scan_result_t const * p_scan,
                                  packed_barcode_result_t result);
static int32_t  barcode_position(int32_t left, int32_t right);

/*!
 * @brief Nothing to set up: the sensor's ADC pin belongs to line_init().
 */
void
barcode_init (void)
{
    gb_busy        = false;
    g_last_count   = 0u;
    g_last_result  = 0u;
}

/*!
 * @brief Start the barcode task.
 */
void
barcode_start_task (void)
{
    BaseType_t result = xTaskCreate(barcode_task, "barcode",
                                    BARCODE_STACK_WORDS, NULL, PRIO_BARCODE,
                                    NULL);

    configASSERT(pdPASS == result);
}

/*!
 * @brief Is a barcode capture in progress?
 *
 * @return true while capturing.
 */
bool
barcode_busy (void)
{
    return (gb_busy);
}

/*!
 * @brief Map a decoded barcode to a navigation command.
 *
 * The letters start as config.h (BARCODE_LETTER_*); the examiner's list
 * is set from the dashboard (barcode_set_letters). A letter with no action
 * (for example the track's 'Y') maps to NAV_NONE: reported, not acted on.
 *
 * @param[in] p_result  The decoded barcode.
 *
 * @return The command, or NAV_NONE.
 */
packed_nav_cmd_t
barcode_command_for (packed_barcode_result_t const * p_result)
{
    packed_nav_cmd_t command = NAV_NONE;

    if ((0u != p_result->f.valid) && (1u == p_result->f.length))
    {
        /* Cast: c0 is a 6-bit field, so it fits uint8_t. */
        char letter = code39_char((uint8_t) p_result->f.c0);

        if ((letter >= FIRST_LETTER)
            && (letter <= 'Z'))
        {
            /* Cast: the table only holds packed_nav_cmd_t values. */
            command = (packed_nav_cmd_t)
                      g_letter_action[letter - FIRST_LETTER];
        }
    }

    return (command);
}

/*!
 * @brief Set what every letter does (the examiner gives the list on the day).
 *
 * @param[in] p_actions  BARCODE_LETTER_COUNT characters, one per letter
 *                       A..Z: 'L' left, 'R' right, 'S' straight, 'U' U-turn,
 *                       '-' nothing.
 *
 * @return true if every character was valid and the list is now in use
 *         (false: nothing changed).
 */
bool
barcode_set_letters (char const * p_actions)
{
    uint8_t actions[BARCODE_LETTER_COUNT];
    bool    b_valid = (NULL != p_actions);

    for (uint32_t index = 0u; b_valid && (index < BARCODE_LETTER_COUNT);
         index++)
    {
        b_valid = false;

        for (uint32_t code = 0u; code < ACTION_CODES; code++)
        {
            if (g_action_codes[code] == p_actions[index])
            {
                /* Cast: code < 5, a packed_nav_cmd_t value. */
                actions[index] = (uint8_t) code;
                b_valid        = true;
            }
        }
    }

    for (uint32_t index = 0u; b_valid && (index < BARCODE_LETTER_COUNT);
         index++)
    {
        g_letter_action[index] = actions[index];
    }

    return (b_valid);
}

/*!
 * @brief What every letter does now (same layout as barcode_set_letters).
 *
 * @param[out] p_actions  BARCODE_LETTER_COUNT characters.
 */
void
barcode_get_letters (char * p_actions)
{
    for (uint32_t index = 0u; index < BARCODE_LETTER_COUNT; index++)
    {
        uint8_t action = g_letter_action[index];

        p_actions[index] = (action < ACTION_CODES) ? g_action_codes[action]
                                                   : g_action_codes[0];
    }
}

/*!
 * @brief Was the last capture measured by time (the wheels did not turn,
 * for example when the car slid over the sheet in a hand test)?
 *
 * @return true if it was binned by time instead of by encoder count.
 */
bool
barcode_last_by_time (void)
{
    return (gb_last_by_time);
}

/*!
 * @brief Does the barcode sensor see dark right now (more than
 * BARCODE_TRIGGER / 2 above the white level it follows)?
 *
 * @return true for dark (a bar), false for white.
 */
bool
barcode_sensor_dark (void)
{
    return (gb_dark_now);
}

/*!
 * @brief Drop any capture in progress (the controller calls this after an
 * obstacle bypass: crossing the line on the way back started a capture
 * that kept the car in slow barcode mode, 10 Nov).
 */
void
barcode_cancel (void)
{
    gb_cancel = true;
}

/*!
 * @brief Which capture barcode_get_last() would return: it changes each
 * time a new capture is kept (so telemetry can send each one once).
 *
 * @return The capture number (wraps at 256).
 */
uint8_t
barcode_last_number (void)
{
    return (g_last_number);
}

/*!
 * @brief Copy the last capture (for the USB console and telemetry).
 *
 * @param[out] p_bins     Receives the readings, one per encoder count.
 * @param[in]  max_count  Room in p_bins.
 * @param[out] p_scan     Receives what the decoder found.
 * @param[out] p_result   Receives the decode result (.f.valid = 0 if the
 *                        capture did not decode).
 *
 * @return The number of readings copied (0 = nothing captured yet).
 */
uint16_t
barcode_get_last (uint16_t * p_bins, uint16_t max_count,
                  barcode_scan_result_t * p_scan,
                  packed_barcode_result_t * p_result)
{
    platform_critical_t saved = platform_critical_enter();
    uint16_t            count = (g_last_count < max_count) ? g_last_count
                                                           : max_count;

    for (uint32_t index = 0u; index < count; index++)
    {
        p_bins[index] = g_last_bins[index];
    }

    *p_scan       = g_last_scan;
    p_result->raw = g_last_result;
    platform_critical_exit(saved);

    return (count);
}

/*!
 * @brief The barcode task: sample, follow the white level, capture by
 * distance, decode.
 *
 * @param[in] p_arg  Unused.
 */
static void
barcode_task (void * p_arg)
{
    /* Casts: the config constants are small and positive. */
    int32_t const trigger    = (int32_t) BARCODE_TRIGGER;
    int32_t const end_counts = (int32_t) BARCODE_END_COUNTS;
    TickType_t    wake       = xTaskGetTickCount();
    /* Cast: a 12-bit reading, signed for the level arithmetic. */
    int32_t       value      = (int32_t) line_read_outer();
    int32_t       white_x16  = value * (1 << BASELINE_SHIFT);
    int32_t       last_dark  = 0;
    uint32_t      quiet_ms   = 0u;
    uint32_t      capture_ms = 0u;

    (void) p_arg;

    for (;;)
    {
        int32_t position;
        int32_t white;
        int32_t left;
        int32_t right;

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(BARCODE_SAMPLE_MS));
        motion_get_counts(&left, &right);
        position = barcode_position(left, right);
        /* Cast: a 12-bit reading, signed for the level arithmetic. */
        value    = (int32_t) line_read_outer();
        white    = white_x16 / (1 << BASELINE_SHIFT);
        /* The same "dark" test the capture uses (shown on LED 2 in idle). */
        gb_dark_now = (value > (white + (trigger / 2)));

        if (gb_cancel)
        {
            gb_cancel       = false;
            gb_busy         = false;
            g_history_count = 0u;
        }

        if (!gb_busy)
        {
            barcode_remember(position, value, left, right);

            if (value > (white + trigger))
            {
                barcode_start_capture(position);
                last_dark  = position;
                quiet_ms   = 0u;
                capture_ms = 0u;
            }
            else if (value < (white + (trigger / 2)))
            {
                /* Follow the white level: quickly down, slowly up. */
                int32_t step = (value * (1 << BASELINE_SHIFT)) - white_x16;

                white_x16 += (step < 0) ? (step / (1 << BASELINE_DOWN))
                                        : (step / (1 << BASELINE_UP));
            }
            else
            {
                /* Grey: neither a trigger nor white. */
            }
        }
        else
        {
            bool const b_dark = (value > (white + (trigger / 2)));

            barcode_add(position, value);
            barcode_raw_add(value, left, right);
            last_dark  = b_dark ? position : last_dark;
            quiet_ms   = b_dark ? 0u : (quiet_ms + BARCODE_SAMPLE_MS);
            capture_ms += BARCODE_SAMPLE_MS;

            /* End 25 mm past the last dark spot, or (car stopped, or a
             * hand test where the wheels slide) after a quiet time. Always
             * end past the last bin or after BARCODE_MAX_MS: on 10 Nov a
             * capture started on a curve never ended (the track read just
             * "dark" enough) and kept the car in barcode mode for minutes.
             */
            if ((abs(position - last_dark) >= end_counts)
                || (quiet_ms >= BARCODE_QUIET_MS)
                /* Cast: BARCODE_SCAN_MAX_BINS = 1024 fits int32_t. */
                || ((position - g_origin)
                    >= (int32_t) BARCODE_SCAN_MAX_BINS)
                || (capture_ms >= BARCODE_MAX_MS))
            {
                barcode_finish_capture();
            }
        }
    }
}

/*!
 * @brief Keep a reading in the pre-trigger history.
 *
 * @param[in] position  Encoder count.
 * @param[in] value     ADC reading.
 * @param[in] left      Left wheel count.
 * @param[in] right     Right wheel count.
 */
static void
barcode_remember (int32_t position, int32_t value, int32_t left,
                  int32_t right)
{
    g_history[g_history_next].position = position;
    g_history[g_history_next].left     = left;
    g_history[g_history_next].right    = right;
    /* Cast: a 12-bit reading. */
    g_history[g_history_next].value    = (uint16_t) value;
    g_history_next  = (g_history_next + 1u) % HISTORY;
    g_history_count = (g_history_count < HISTORY) ? (g_history_count + 1u)
                                                  : HISTORY;
}

/*!
 * @brief Begin a capture starting PRE_BINS before this position (the car
 * drives forwards, so the counts rise), replaying the history.
 *
 * @param[in] position  Encoder count at the trigger.
 */
static void
barcode_start_capture (int32_t position)
{
    /* Cast: PRE_BINS = 128 fits int32_t. */
    g_origin = position - (int32_t) PRE_BINS;

    for (uint32_t index = 0u; index < BARCODE_SCAN_MAX_BINS; index++)
    {
        g_sums[index]      = 0u;
        g_hits[index]      = 0u;
        g_time_sums[index] = 0u;
    }

    g_samples = 0u;
    g_lowest  = position;
    g_highest = position;

    if (!gb_raw_locked)
    {
        uint32_t first = ((g_history_next + HISTORY) - g_history_count)
                         % HISTORY;

        g_raw_count = 0u;
        g_raw_left  = g_history[first].left;
        g_raw_right = g_history[first].right;
    }

    for (uint32_t step = 0u; step < g_history_count; step++)
    {
        uint32_t slot = ((g_history_next + HISTORY) - g_history_count + step)
                        % HISTORY;

        barcode_add(g_history[slot].position, g_history[slot].value);
        barcode_raw_add(g_history[slot].value, g_history[slot].left,
                        g_history[slot].right);
    }

    g_history_count = 0u;
    gb_busy         = true;
}

/*!
 * @brief Add one reading to its encoder-count bin.
 *
 * @param[in] position  Encoder count.
 * @param[in] value     ADC reading.
 */
static void
barcode_add (int32_t position, int32_t value)
{
    int32_t const  bin  = position - g_origin;
    uint32_t const slot = g_samples / TIME_BIN_SAMPLES;

    if (slot < BARCODE_SCAN_MAX_BINS)
    {
        /* Cast: a 12-bit reading, never negative. */
        g_time_sums[slot] += (uint32_t) value;
        g_samples++;
    }

    g_lowest  = (position < g_lowest) ? position : g_lowest;
    g_highest = (position > g_highest) ? position : g_highest;

    /* Cast: the bin is checked to be inside the array first. */
    if ((bin >= 0) && (bin < (int32_t) BARCODE_SCAN_MAX_BINS)
        && (g_hits[bin] < HITS_MAX))
    {
        /* Cast: a 12-bit reading, never negative. */
        g_sums[bin] += (uint32_t) value;
        g_hits[bin]++;
    }
}

/*!
 * @brief Turn the capture into one reading per bin: by encoder count, or
 * by time if the wheels did not turn.
 *
 * @return The number of bins in g_bins.
 */
static uint16_t
barcode_build_bins (void)
{
    uint16_t result = 0u;

    gb_by_time = ((g_highest - g_lowest) < MIN_MOVED_COUNTS);

    if (gb_by_time)
    {
        uint32_t const full = g_samples / TIME_BIN_SAMPLES;

        for (uint32_t index = 0u; index < full; index++)
        {
            /* Cast: an average of 12-bit readings. */
            g_bins[index] = (uint16_t) (g_time_sums[index] / TIME_BIN_SAMPLES);
        }

        /* Cast: at most BARCODE_SCAN_MAX_BINS. */
        result = (uint16_t) full;
    }
    else
    {
        result = barcode_build_distance_bins();
    }

    return (result);
}

/*!
 * @brief Average the encoder-count bins and fill the gaps (counts skipped at
 * speed) by straight lines between their neighbours.
 *
 * @return The number of bins in g_bins (from the first to the last one
 *         that has a reading), 0 if none.
 */
static uint16_t
barcode_build_distance_bins (void)
{
    uint32_t first = BARCODE_SCAN_MAX_BINS;
    uint32_t last  = 0u;
    uint32_t count = 0u;
    uint32_t known = 0u;          /* Last bin that had a reading. */

    for (uint32_t index = 0u; index < BARCODE_SCAN_MAX_BINS; index++)
    {
        if (0u != g_hits[index])
        {
            first = (first > index) ? index : first;
            last  = index;
        }
    }

    for (uint32_t index = first; index <= last; index++)
    {
        if (0u != g_hits[index])
        {
            /* Cast: an average of 12-bit readings. */
            g_bins[count] = (uint16_t) (g_sums[index] / g_hits[index]);

            for (uint32_t gap = known + 1u; (index > first) && (gap < index);
                 gap++)
            {
                /* Casts: 12-bit readings, signed for the slope. */
                int32_t const start = (int32_t) g_bins[known - first];
                int32_t const end   = (int32_t) g_bins[count];
                /* Casts: bin distances below 1024. */
                int32_t const part  = (int32_t) (gap - known);
                int32_t const whole = (int32_t) (index - known);

                /* Cast: a value between two 12-bit readings. */
                g_bins[gap - first] = (uint16_t) (start + (((end - start)
                                                            * part) / whole));
            }

            known = index;
        }

        count++;
    }

    /* Cast: at most BARCODE_SCAN_MAX_BINS. */
    return ((first <= last) ? (uint16_t) count : 0u);
}

/*!
 * @brief End the capture: decode it, post it if it looked like a barcode,
 * keep it for the console.
 */
static void
barcode_finish_capture (void)
{
    barcode_scan_result_t     scan;
    packed_barcode_result_t   result = { .raw = 0u };
    packed_controller_event_t event  = { .raw = 0u };
    uint16_t const            count  = barcode_build_bins();

    /* The 15-bar position fallback needs real distances: on a capture
     * binned by time (wheels still, car held by hand) it read noise as
     * 'O' (10 Nov), so only the thick-bar decoder is trusted there.
     */
    if ((barcode_scan_decode(g_bins, count, &scan))
        && (!((gb_by_time) && (scan.b_by_position))))
    {
        result.f.valid   = 1u;
        result.f.length  = 1u;
        result.f.c0      = code39_index(scan.letter);
        result.f.c1      = CODE39_NO_SYMBOL;
        result.f.c2      = CODE39_NO_SYMBOL;
        result.f.command = barcode_command_for(&result);
    }

    if (scan.strong_peaks >= BARCODE_MIN_PEAKS)
    {
        event.f.type    = EVT_BARCODE;
        event.f.payload = result.raw & EVENT_PAYLOAD_MASK;   /* 24 bits. */

        /* A barcode must not be lost: wait for room if the controller is
         * busy in a blocking move (its queue can fill meanwhile).
         */
        if (!controller_post_event_wait(event, POST_WAIT_MS))
        {
            printf("BARCODE result lost: controller queue full\n");
        }
    }

    if (scan.strong_peaks >= MIN_SAVED_PEAKS)
    {
        barcode_save_last(count, &scan, result);

        if ((!gb_raw_locked) && (g_raw_count > 0u))
        {
            g_raw_number  = g_last_number;
            gb_raw_locked = true;       /* Until telemetry has sent it. */
        }
    }

    gb_busy = false;
}

/*!
 * @brief Keep a copy of a capture for barcode_get_last().
 *
 * @param[in] count   Number of bins in g_bins.
 * @param[in] p_scan  What the decoder found.
 * @param[in] result  The decode result.
 */
static void
barcode_save_last (uint16_t count, barcode_scan_result_t const * p_scan,
                   packed_barcode_result_t result)
{
    platform_critical_t saved = platform_critical_enter();

    for (uint32_t index = 0u; index < count; index++)
    {
        g_last_bins[index] = g_bins[index];
    }

    g_last_count    = count;
    g_last_scan     = *p_scan;
    g_last_result   = result.raw;
    gb_last_by_time = gb_by_time;
    g_last_number++;
    platform_critical_exit(saved);
}

/*!
 * @brief Keep one raw sample and each wheel's movement since the last one
 * (only while the raw buffer is not locked for sending).
 *
 * @param[in] value  ADC reading.
 * @param[in] left   Left wheel count.
 * @param[in] right  Right wheel count.
 */
static void
barcode_raw_add (int32_t value, int32_t left, int32_t right)
{
    if ((!gb_raw_locked) && (g_raw_count < RAW_MAX))
    {
        packed_barcode_raw_t sample = { .raw = 0u };

        /* Cast: a 12-bit reading. */
        sample.f.value   = (uint32_t) value;
        sample.f.d_left  = packed_to_field(packed_clamp_i32(
            left - g_raw_left, -BARCODE_DELTA_MAX - 1, BARCODE_DELTA_MAX),
            BARCODE_DELTA_BITS);
        sample.f.d_right = packed_to_field(packed_clamp_i32(
            right - g_raw_right, -BARCODE_DELTA_MAX - 1, BARCODE_DELTA_MAX),
            BARCODE_DELTA_BITS);
        g_raw[g_raw_count] = sample;
        g_raw_count++;
    }

    g_raw_left  = left;
    g_raw_right = right;
}

/*!
 * @brief Is a capture's raw data waiting to be sent?
 *
 * @param[out] p_number  Its capture number (as barcode_last_number()).
 * @param[out] p_count   Its number of samples.
 *
 * @return true if one is waiting (locked until barcode_raw_release()).
 */
bool
barcode_raw_ready (uint8_t * p_number, uint16_t * p_count)
{
    bool const b_ready = gb_raw_locked;

    if (b_ready)
    {
        *p_number = g_raw_number;
        *p_count  = g_raw_count;
    }

    return (b_ready);
}

/*!
 * @brief The raw samples of the waiting capture. Only valid between
 * barcode_raw_ready() returning true and barcode_raw_release(): the barcode
 * task does not write them meanwhile.
 *
 * @return The samples.
 */
packed_barcode_raw_t const *
barcode_raw_samples (void)
{
    return (g_raw);
}

/*!
 * @brief The raw data has been sent (or can't be): free it for the next
 * capture.
 */
void
barcode_raw_release (void)
{
    gb_raw_locked = false;
}

/*!
 * @brief Distance the barcode sensor has moved along the barcode.
 *
 * The middle of the car moves (left + right) / 2 counts. The sensor sits
 * BARCODE_SENSOR_LEFT_MM to the left of it, so when the car turns left by
 * (right - left) x mm_per_count / track radians it moves that angle x the
 * offset less than the middle (more when turning right). Without this,
 * the wobble while following stretches and squashes the bars (10 Nov).
 *
 * @return Encoder counts (0.31 mm each).
 */
static int32_t
barcode_position (int32_t left, int32_t right)
{
    float32_t mm_per_count;
    float32_t track_mm;
    float32_t position;

    motion_get_calibration(&mm_per_count, &track_mm);
    /* Casts: counts stay far below 2^24, exact in float. */
    position = ((float32_t) left + (float32_t) right) * 0.5f;

    if (track_mm > 0.0f)
    {
        /* Cast: as above. */
        position -= (BARCODE_SENSOR_LEFT_MM / track_mm)
                    * (float32_t) (right - left);
    }

    /* Cast: rounded counts, within the int32_t range. */
    return ((int32_t) lroundf(position));
}

/*** end of file ***/
