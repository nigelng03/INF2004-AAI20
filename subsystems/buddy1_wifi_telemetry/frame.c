#include "frame.h"
#include <string.h>

void bits_put(uint8_t *buf, uint16_t *bitpos, uint32_t value, uint8_t nbits) {
    for (int8_t b = (int8_t)(nbits - 1); b >= 0; b--) {
        uint16_t byte = (uint16_t)(*bitpos >> 3);
        uint8_t mask = (uint8_t)(0x80u >> (*bitpos & 7u));
        if ((value >> b) & 1u) {
            buf[byte] |= mask;
        } else {
            buf[byte] &= (uint8_t)~mask;
        }
        (*bitpos)++;
    }
}

uint32_t bits_get(const uint8_t *buf, uint16_t *bitpos, uint8_t nbits) {
    uint32_t v = 0;
    for (uint8_t i = 0; i < nbits; i++) {
        uint16_t byte = (uint16_t)(*bitpos >> 3);
        uint8_t mask = (uint8_t)(0x80u >> (*bitpos & 7u));
        v = (v << 1) | ((buf[byte] & mask) ? 1u : 0u);
        (*bitpos)++;
    }
    return v;
}

int32_t bits_get_signed(const uint8_t *buf, uint16_t *bitpos, uint8_t nbits) {
    uint32_t v = bits_get(buf, bitpos, nbits);
    uint32_t sign = 1u << (nbits - 1);
    return (int32_t)((v ^ sign) - sign);       /* sign-extend two's complement */
}

static uint32_t twos(int32_t v, uint8_t nbits) {
    return (uint32_t)v & ((1u << nbits) - 1u);
}

void frame_pack_telemetry(const telemetry_t *t, uint8_t out[TELEMETRY_FRAME_BYTES]) {
    uint16_t p = 0;
    memset(out, 0, TELEMETRY_FRAME_BYTES);
    bits_put(out, &p, FRAME_VERSION, 3);
    bits_put(out, &p, t->seq, 8);
    bits_put(out, &p, (uint32_t)t->state, STATE_BITS);
    bits_put(out, &p, (uint32_t)t->stop_reason, STOP_BITS);
    bits_put(out, &p, (uint32_t)t->pending_nav, NAV_BITS);
    bits_put(out, &p, t->faults, FAULT_BITS);
    bits_put(out, &p, twos(clamp_i32(t->speed_left, -1023, 1023), 11), 11);
    bits_put(out, &p, twos(clamp_i32(t->speed_right, -1023, 1023), 11), 11);
    bits_put(out, &p, t->distance_cm, 16);
    bits_put(out, &p, twos(clamp_i32(t->line_error, -15, 15), 5), 5);
    bits_put(out, &p, t->line_lost, 1);
    bits_put(out, &p, t->crossing, 1);
    bits_put(out, &p, t->off_track, 1);
    bits_put(out, &p, (uint32_t)clamp_i32(t->obstacle_cm, 0, 511), 9);
    bits_put(out, &p, twos(t->pitch_half_deg, 8), 8);
    bits_put(out, &p, (uint32_t)(t->barcode_symbol & 0x3F), 6);
    bits_put(out, &p, t->hump_peak_mm, 8);
}

bool frame_unpack_telemetry(const uint8_t in[TELEMETRY_FRAME_BYTES], telemetry_t *t) {
    uint16_t p = 0;
    if (bits_get(in, &p, 3) != FRAME_VERSION) return false;
    t->seq = (uint8_t)bits_get(in, &p, 8);
    t->state = (vehicle_state_t)bits_get(in, &p, STATE_BITS);
    t->stop_reason = (stop_reason_t)bits_get(in, &p, STOP_BITS);
    t->pending_nav = (nav_cmd_t)bits_get(in, &p, NAV_BITS);
    t->faults = (fault_mask_t)bits_get(in, &p, FAULT_BITS);
    t->speed_left = (int16_t)bits_get_signed(in, &p, 11);
    t->speed_right = (int16_t)bits_get_signed(in, &p, 11);
    t->distance_cm = (uint16_t)bits_get(in, &p, 16);
    t->line_error = (int8_t)bits_get_signed(in, &p, 5);
    t->line_lost = bits_get(in, &p, 1);
    t->crossing = bits_get(in, &p, 1);
    t->off_track = bits_get(in, &p, 1);
    t->obstacle_cm = (uint16_t)bits_get(in, &p, 9);
    t->pitch_half_deg = (int8_t)bits_get_signed(in, &p, 8);
    t->barcode_symbol = (uint8_t)bits_get(in, &p, 6);
    t->hump_peak_mm = (uint8_t)bits_get(in, &p, 8);
    return true;
}

void frame_pack_heartbeat(uint32_t uptime_s, int8_t rssi, uint8_t out[HEARTBEAT_FRAME_BYTES]) {
    uint16_t p = 0;
    memset(out, 0, HEARTBEAT_FRAME_BYTES);
    bits_put(out, &p, FRAME_VERSION, 3);
    bits_put(out, &p, uptime_s > 0x1FFFFF ? 0x1FFFFF : uptime_s, 21);
    bits_put(out, &p, twos(rssi, 8), 8);
}

void frame_pack_event(controller_event_t e, uint8_t out[EVENT_FRAME_BYTES]) {
    uint16_t p = 0;
    memset(out, 0, EVENT_FRAME_BYTES);
    bits_put(out, &p, e.f.type, EVENT_TYPE_BITS);
    bits_put(out, &p, e.f.payload, 28);
}

uint8_t frame_pack_command(remote_cmd_t cmd, uint8_t arg) {
    return (uint8_t)((((uint32_t)cmd & 0x7u) << 5) | (arg & 0x1Fu));
}

bool frame_unpack_command(const uint8_t *in, uint16_t len, command_t *c) {
    if (len != COMMAND_FRAME_BYTES) return false;
    uint8_t cmd = (uint8_t)(in[0] >> 5);
    if (cmd == RCMD_NONE || cmd >= RCMD_COUNT) return false;
    if (cmd == RCMD_NAV && (in[0] & 0x1Fu) >= NAV_COUNT) return false;
    c->f.cmd = cmd;
    c->f.arg = in[0] & 0x1Fu;
    return true;
}
