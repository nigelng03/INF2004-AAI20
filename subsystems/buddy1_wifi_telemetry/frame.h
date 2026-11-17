/** @file frame.h
 *
 * @brief Compact binary MQTT payloads (pure C, host-tested).
 *
 * All frames are packed MSB-first with explicit shifts (no compiler
 * bit-field layout), so the byte format below is exact and the same on every
 * machine. A Python decoder for the PC side is in tools/decode_frames.py.
 *
 * TELEMETRY  topic robocar/<id>/t   14 bytes (105 bits used, vs ~250 bytes
 *                                   of JSON)
 *   field          bits  range / meaning
 *   version          3   1
 *   seq              8   0..255, wraps
 *   state            3   packed_vehicle_state_t
 *   stop_reason      3   packed_stop_reason_t
 *   pending_nav      3   packed_nav_cmd_t
 *   faults           8   fault bitmask (packed.h)
 *   speed_left      11   -1023..1023 mm/s (two's complement)
 *   speed_right     11   -1023..1023 mm/s
 *   distance_cm     16   0..65535 cm since start (655 m)
 *   line_error       5   -15..15 (+ = line to the left)
 *   line_lost        1
 *   crossing         1
 *   off_track        1
 *   obstacle_cm      9   0..510 cm, 511 = no echo
 *   pitch_half_deg   8   -128..127 (x0.5 deg)
 *   barcode_symbol   6   Code 39 index 0..43, 63 = none yet
 *   hump_peak_mm     8   last hump height 0..255 mm
 *   (7 spare bits, zero)
 *
 * HEARTBEAT  topic robocar/<id>/hb  4 bytes
 *   version 3 | uptime_s 21 (0..24 days) | rssi 8 (signed dBm)
 *
 * EVENT      topic robocar/<id>/e   4 bytes  = controller event
 *   type 4 | payload 28
 *
 * COMMAND    topic robocar/<id>/c   1 byte (car subscribes)
 *   command 3 | argument 5
 *     1 START, 2 STOP, 3 SPEED (arg = mm/s / 16, 0..31 -> 0..496 mm/s),
 *     4 NAV (arg = packed_nav_cmd_t)
 *
 * LIVE       topic robocar/<id>/f   19 bytes, every LIVE_PERIOD_MS
 *                                   (149 bits used) for tools/live.py
 *   field          bits  range / meaning
 *   version          3   1
 *   seq              8   0..255, wraps
 *   state            3   packed_vehicle_state_t
 *   ir_edge         12   raw ADC 0..4095 (right line sensor)
 *   ir_center       12   raw ADC 0..4095 (middle line sensor)
 *   ir_outer        12   raw ADC 0..4095 (barcode sensor)
 *   line_error       5   -15..15
 *   line_lost        1
 *   crossing         1
 *   barcode_busy     1   a barcode capture is in progress
 *   speed_left      11   -1023..1023 mm/s
 *   speed_right     11   -1023..1023 mm/s
 *   distance_mm     16   0..65535 mm since start, wraps
 *   roll_10th_deg   10   -512..511 (x0.1 deg)
 *   lift_10th_mm     9   one-wheel lift 0..511 (x0.1 mm)
 *   steady           1   roll not shaking
 *   obstacle_cm      9   0..510 cm, 511 = no echo
 *   mag_x           12   compass sensor x, -2048..2047 mG (two's complement)
 *   mag_y           12   compass sensor y, -2048..2047 mG
 *   (3 spare bits, zero)
 *
 * BARCODE    topic robocar/<id>/bc  one capture in up to 8 parts of
 *   CAPTURE                         BARCODE_PART_SAMPLES readings:
 *   header 48 bits: version 3 | capture 5 (0..31, wraps) | part 4 |
 *     parts 4 | count 11 (readings in the capture, 0..1024) |
 *     symbol 6 (Code 39 index, 63 = did not decode) | by_time 1 |
 *     strong_peaks 6 | (8 spare bits, zero)
 *   then the part's readings, 12 bits each (raw ADC, one per encoder
 *   count). The last part may be shorter.
 *
 * BARCODE RAW topic robocar/<id>/br the same capture as every 2 ms sample
 *                                   with each wheel's movement, in up to
 *                                   32 parts of BARCODE_RAW_PART_SAMPLES:
 *   header 32 bits: version 3 | capture 5 | part 6 | parts 6 |
 *     total 12 (samples in the capture, 0..2048)
 *   then per sample 20 bits: value 12 (raw ADC) | d_left 4 | d_right 4
 *   (wheel counts moved since the previous sample, -8..7).
 */

#ifndef FRAME_H
#define FRAME_H

#include <stdbool.h>
#include <stdint.h>
#include "packed.h"

#define FRAME_VERSION         1u
#define TELEMETRY_FRAME_BYTES 14u
#define HEARTBEAT_FRAME_BYTES 4u
#define EVENT_FRAME_BYTES     4u
#define COMMAND_FRAME_BYTES   1u
#define LIVE_FRAME_BYTES      19u
#define BARCODE_HEADER_BYTES  6u
#define BARCODE_PART_SAMPLES  128u
#define BARCODE_SAMPLE_BITS   12u
#define BARCODE_PART_MAX_BYTES (BARCODE_HEADER_BYTES                       \
                                + ((BARCODE_PART_SAMPLES                    \
                                    * BARCODE_SAMPLE_BITS) / 8u))
#define BARCODE_RAW_HEADER_BYTES 4u
#define BARCODE_RAW_PART_SAMPLES 64u
#define BARCODE_RAW_SAMPLE_BITS  20u
#define BARCODE_RAW_PART_MAX_BYTES (BARCODE_RAW_HEADER_BYTES               \
                                    + ((BARCODE_RAW_PART_SAMPLES            \
                                        * BARCODE_RAW_SAMPLE_BITS) / 8u))

/* Unpacked telemetry values (only used while building or reading a frame). */
typedef struct
{
    uint8_t                seq;
    packed_vehicle_state_t state;
    packed_stop_reason_t   stop_reason;
    packed_nav_cmd_t       pending_nav;
    packed_fault_mask_t    faults;
    int16_t                speed_left;
    int16_t                speed_right;
    uint16_t               distance_cm;
    int8_t                 line_error;
    bool                   line_lost;
    bool                   crossing;
    bool                   off_track;
    uint16_t               obstacle_cm;
    int8_t                 pitch_half_deg;
    uint8_t                barcode_symbol;
    uint8_t                hump_peak_mm;
} frame_telemetry_t;

/* Unpacked live values (only used while building or reading a frame). */
typedef struct
{
    uint8_t                seq;
    packed_vehicle_state_t state;
    uint16_t               ir_edge;
    uint16_t               ir_center;
    uint16_t               ir_outer;
    int8_t                 line_error;
    bool                   line_lost;
    bool                   crossing;
    bool                   barcode_busy;
    int16_t                speed_left;
    int16_t                speed_right;
    uint16_t               distance_mm;
    int16_t                roll_10th_deg;
    uint16_t               lift_10th_mm;
    bool                   steady;
    uint16_t               obstacle_cm;
    int16_t                mag_x;
    int16_t                mag_y;
} frame_live_t;

/* Header of one barcode capture part. */
typedef struct
{
    uint8_t  capture;            /* Capture number, low 5 bits used.  */
    uint8_t  part;               /* 0..parts-1.                        */
    uint8_t  parts;              /* 1..8.                              */
    uint16_t count;              /* Readings in the whole capture.     */
    uint8_t  symbol;             /* Code 39 index, 63 = no decode.     */
    bool     by_time;            /* Binned by time (wheels still).     */
    uint8_t  strong_peaks;       /* Dark peaks the decoder found.      */
} frame_barcode_header_t;

/* Header of one raw barcode part. */
typedef struct
{
    uint8_t  capture;            /* Capture number, low 5 bits used.  */
    uint8_t  part;               /* 0..parts-1.                        */
    uint8_t  parts;              /* 1..32.                             */
    uint16_t total;              /* Samples in the whole capture.      */
} frame_raw_header_t;

/* Remote commands: 5 values -> 3 bits. */
typedef enum
{
    RCMD_NONE = 0,
    RCMD_START,
    RCMD_STOP,
    RCMD_SPEED,
    RCMD_NAV,
    RCMD_COUNT
} frame_remote_cmd_t;
_Static_assert(RCMD_COUNT <= 8, "remote command must fit 3 bits");

/* One command byte. The .raw view never leaves the processor; the wire
 * byte is built with shifts in frame_pack_command().
 */
typedef union
{
    struct
    {
        uint8_t arg : 5;
        uint8_t cmd : 3;
    } f;
    uint8_t raw;
} frame_command_t;

void     frame_bits_put(uint8_t * p_buf, uint16_t * p_bitpos, uint32_t value,
                        uint8_t bits);
uint32_t frame_bits_get(uint8_t const * p_buf, uint16_t * p_bitpos,
                        uint8_t bits);
int32_t  frame_bits_get_signed(uint8_t const * p_buf, uint16_t * p_bitpos,
                               uint8_t bits);
void     frame_pack_telemetry(frame_telemetry_t const * p_telemetry,
                              uint8_t * p_out);
bool     frame_unpack_telemetry(uint8_t const * p_in,
                                frame_telemetry_t * p_telemetry);
void     frame_pack_heartbeat(uint32_t uptime_s, int8_t rssi,
                              uint8_t * p_out);
void     frame_pack_event(packed_controller_event_t event, uint8_t * p_out);
bool     frame_unpack_command(uint8_t const * p_in, uint16_t length,
                              frame_command_t * p_command);
uint8_t  frame_pack_command(frame_remote_cmd_t command, uint8_t arg);
void     frame_pack_live(frame_live_t const * p_live, uint8_t * p_out);
uint16_t frame_pack_barcode_part(frame_barcode_header_t const * p_header,
                                 uint16_t const * p_samples, uint16_t samples,
                                 uint8_t * p_out);
uint16_t frame_pack_barcode_raw_part(frame_raw_header_t const * p_header,
                                     packed_barcode_raw_t const * p_samples,
                                     uint16_t samples, uint8_t * p_out);

#endif /* FRAME_H */

/*** end of file ***/
