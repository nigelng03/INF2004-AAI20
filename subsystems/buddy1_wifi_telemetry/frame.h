/*
 * frame.h - compact binary MQTT payloads (pure C, host-tested).
 *
 * All frames are packed MSB-first with explicit shifts (no compiler bit-field
 * layout), so the byte format below is exact and the same on every machine.
 * A Python decoder for the PC side is in tools/decode_frames.py.
 *
 * TELEMETRY  topic robocar/<id>/t   14 bytes (105 bits used, vs ~250 bytes of JSON)
 *   field          bits  range / meaning
 *   version          3   1
 *   seq              8   0..255, wraps
 *   state            3   vehicle_state_t
 *   stop_reason      3   stop_reason_t
 *   pending_nav      3   nav_cmd_t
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
 * EVENT      topic robocar/<id>/e   4 bytes  = controller_event_t
 *   type 4 | payload 28
 *
 * COMMAND    topic robocar/<id>/c   1 byte (car subscribes)
 *   command 3 | argument 5
 *     1 START, 2 STOP, 3 SPEED (arg = mm/s / 16, 0..31 -> 0..496 mm/s),
 *     4 NAV (arg = nav_cmd_t)
 */
#ifndef FRAME_H
#define FRAME_H

#include <stdint.h>
#include <stdbool.h>
#include "packed.h"

#define FRAME_VERSION 1
#define TELEMETRY_FRAME_BYTES 14
#define HEARTBEAT_FRAME_BYTES 4
#define EVENT_FRAME_BYTES 4
#define COMMAND_FRAME_BYTES 1

typedef struct {
    uint8_t seq;
    vehicle_state_t state;
    stop_reason_t stop_reason;
    nav_cmd_t pending_nav;
    fault_mask_t faults;
    int16_t speed_left, speed_right;
    uint16_t distance_cm;
    int8_t line_error;
    bool line_lost, crossing, off_track;
    uint16_t obstacle_cm;
    int8_t pitch_half_deg;
    uint8_t barcode_symbol;
    uint8_t hump_peak_mm;
} telemetry_t;

typedef enum {
    RCMD_NONE = 0,
    RCMD_START,
    RCMD_STOP,
    RCMD_SPEED,
    RCMD_NAV,
    RCMD_COUNT
} remote_cmd_t;
_Static_assert(RCMD_COUNT <= 8, "remote command must fit 3 bits");

typedef union {
    struct {
        uint8_t arg : 5;
        uint8_t cmd : 3;
    } f;
    uint8_t raw;
} command_t;

/* Generic MSB-first bit packing (exposed for tests). */
void bits_put(uint8_t *buf, uint16_t *bitpos, uint32_t value, uint8_t nbits);
uint32_t bits_get(const uint8_t *buf, uint16_t *bitpos, uint8_t nbits);
int32_t bits_get_signed(const uint8_t *buf, uint16_t *bitpos, uint8_t nbits);

void frame_pack_telemetry(const telemetry_t *t, uint8_t out[TELEMETRY_FRAME_BYTES]);
bool frame_unpack_telemetry(const uint8_t in[TELEMETRY_FRAME_BYTES], telemetry_t *t);

void frame_pack_heartbeat(uint32_t uptime_s, int8_t rssi, uint8_t out[HEARTBEAT_FRAME_BYTES]);
void frame_pack_event(controller_event_t e, uint8_t out[EVENT_FRAME_BYTES]);

/* Returns false if the byte is not a valid command. */
bool frame_unpack_command(const uint8_t *in, uint16_t len, command_t *c);
uint8_t frame_pack_command(remote_cmd_t cmd, uint8_t arg);

#endif
