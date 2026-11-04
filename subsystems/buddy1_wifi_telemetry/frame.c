/** @file frame.c
 *
 * @brief Buddy 1: MSB-first bit packing of the MQTT payloads.
 */

#include <string.h>
#include "frame.h"

#define BITS_PER_BYTE_SHIFT 3u       /* bitpos / 8.                    */
#define BIT_IN_BYTE_MASK    7u       /* bitpos % 8.                    */
#define TOP_BIT_OF_BYTE     0x80u
#define VERSION_BITS        3u
#define SEQ_BITS            8u
#define DISTANCE_BITS       16u
#define FLAG_BITS           1u
#define OBSTACLE_BITS       9u
#define OBSTACLE_MAX        511
#define PITCH_BITS          8u
#define BARCODE_BITS        6u
#define BARCODE_MASK        0x3Fu
#define HUMP_BITS           8u
#define UPTIME_BITS         21u
#define UPTIME_MAX          0x1FFFFFu
#define RSSI_BITS           8u
#define CMD_SHIFT           5u
#define CMD_MASK            0x7u
#define ARG_MASK            0x1Fu

/*!
 * @brief Append a value MSB-first at a bit position.
 *
 * @param[in,out] p_buf     The frame (bits not written keep their value).
 * @param[in,out] p_bitpos  The bit position; advanced by bits.
 * @param[in]     value     The value (its low `bits` bits are used).
 * @param[in]     bits      Number of bits, 1..32.
 */
void
frame_bits_put (uint8_t * p_buf, uint16_t * p_bitpos, uint32_t value,
                uint8_t bits)
{
    for (uint32_t remaining = bits; remaining > 0u; remaining--)
    {
        /* Casts: *p_bitpos widened first; the mask is one bit of a byte. */
        uint32_t byte = ((uint32_t) *p_bitpos) >> BITS_PER_BYTE_SHIFT;
        uint8_t  mask = (uint8_t) (TOP_BIT_OF_BYTE
                                   >> (((uint32_t) *p_bitpos)
                                       & BIT_IN_BYTE_MASK));

        if (0u != ((value >> (remaining - 1u)) & 1u))
        {
            p_buf[byte] |= mask;
        }
        else
        {
            /* Cast: the inverted mask is cut back to one byte. */
            p_buf[byte] &= (uint8_t) (~mask);
        }

        (*p_bitpos)++;
    }
}

/*!
 * @brief Read an unsigned value MSB-first at a bit position.
 *
 * @param[in]     p_buf     The frame.
 * @param[in,out] p_bitpos  The bit position; advanced by bits.
 * @param[in]     bits      Number of bits, 1..32.
 *
 * @return The value.
 */
uint32_t
frame_bits_get (uint8_t const * p_buf, uint16_t * p_bitpos, uint8_t bits)
{
    uint32_t value = 0u;

    for (uint32_t count = 0u; count < bits; count++)
    {
        /* Casts: *p_bitpos widened before the bit arithmetic. */
        uint32_t byte = ((uint32_t) *p_bitpos) >> BITS_PER_BYTE_SHIFT;
        uint32_t mask = TOP_BIT_OF_BYTE >> (((uint32_t) *p_bitpos)
                                            & BIT_IN_BYTE_MASK);

        value = (value << 1u) | ((0u != (p_buf[byte] & mask)) ? 1u : 0u);
        (*p_bitpos)++;
    }

    return (value);
}

/*!
 * @brief Read a two's-complement value MSB-first at a bit position.
 *
 * @param[in]     p_buf     The frame.
 * @param[in,out] p_bitpos  The bit position; advanced by bits.
 * @param[in]     bits      Number of bits, 1..31.
 *
 * @return The sign-extended value.
 */
int32_t
frame_bits_get_signed (uint8_t const * p_buf, uint16_t * p_bitpos,
                       uint8_t bits)
{
    return (packed_sign_extend(frame_bits_get(p_buf, p_bitpos, bits), bits));
}

/*!
 * @brief Pack a telemetry frame (TELEMETRY_FRAME_BYTES).
 *
 * @param[in]  p_telemetry  The values.
 * @param[out] p_out        TELEMETRY_FRAME_BYTES bytes.
 */
void
frame_pack_telemetry (frame_telemetry_t const * p_telemetry, uint8_t * p_out)
{
    uint16_t bitpos = 0u;

    memset(p_out, 0, TELEMETRY_FRAME_BYTES);
    frame_bits_put(p_out, &bitpos, FRAME_VERSION, VERSION_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->seq, SEQ_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->state, STATE_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->stop_reason, STOP_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->pending_nav, NAV_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->faults, FAULT_BITS);
    frame_bits_put(p_out, &bitpos, packed_to_field(packed_clamp_i32(
        p_telemetry->speed_left, -SPEED_FIELD_MAX, SPEED_FIELD_MAX),
        SPEED_FIELD_BITS), SPEED_FIELD_BITS);
    frame_bits_put(p_out, &bitpos, packed_to_field(packed_clamp_i32(
        p_telemetry->speed_right, -SPEED_FIELD_MAX, SPEED_FIELD_MAX),
        SPEED_FIELD_BITS), SPEED_FIELD_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->distance_cm, DISTANCE_BITS);
    frame_bits_put(p_out, &bitpos, packed_to_field(packed_clamp_i32(
        p_telemetry->line_error, -LINE_ERROR_MAX, LINE_ERROR_MAX),
        LINE_ERROR_BITS), LINE_ERROR_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->line_lost, FLAG_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->crossing, FLAG_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->off_track, FLAG_BITS);
    /* Cast: clamped to 0..511 first. */
    frame_bits_put(p_out, &bitpos, (uint32_t) packed_clamp_i32(
        p_telemetry->obstacle_cm, 0, OBSTACLE_MAX), OBSTACLE_BITS);
    frame_bits_put(p_out, &bitpos,
                   packed_to_field(p_telemetry->pitch_half_deg, PITCH_BITS),
                   PITCH_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->barcode_symbol & BARCODE_MASK,
                   BARCODE_BITS);
    frame_bits_put(p_out, &bitpos, p_telemetry->hump_peak_mm, HUMP_BITS);
}

/*!
 * @brief Unpack a telemetry frame (used by the host tests).
 *
 * @param[in]  p_in         TELEMETRY_FRAME_BYTES bytes.
 * @param[out] p_telemetry  The values.
 *
 * @return false if the frame version is not FRAME_VERSION.
 */
bool
frame_unpack_telemetry (uint8_t const * p_in, frame_telemetry_t * p_telemetry)
{
    uint16_t bitpos  = 0u;
    bool     b_valid = (FRAME_VERSION
                        == frame_bits_get(p_in, &bitpos, VERSION_BITS));

    if (b_valid)
    {
        /* Casts below: each value has at most its field's width, which
         * fits the destination type.
         */
        p_telemetry->seq         = (uint8_t) frame_bits_get(p_in, &bitpos,
                                                            SEQ_BITS);
        p_telemetry->state       = (packed_vehicle_state_t)
                                   frame_bits_get(p_in, &bitpos, STATE_BITS);
        p_telemetry->stop_reason = (packed_stop_reason_t)
                                   frame_bits_get(p_in, &bitpos, STOP_BITS);
        /* Cast: 3-bit field into the nav enum. */
        p_telemetry->pending_nav = (packed_nav_cmd_t)
                                   frame_bits_get(p_in, &bitpos, NAV_BITS);
        /* Cast: 8-bit field into the 8-bit mask. */
        p_telemetry->faults      = (packed_fault_mask_t)
                                   frame_bits_get(p_in, &bitpos, FAULT_BITS);
        /* Cast: 11-bit signed field fits int16_t. */
        p_telemetry->speed_left  = (int16_t) frame_bits_get_signed(
            p_in, &bitpos, SPEED_FIELD_BITS);
        /* Cast: 11-bit signed field fits int16_t. */
        p_telemetry->speed_right = (int16_t) frame_bits_get_signed(
            p_in, &bitpos, SPEED_FIELD_BITS);
        /* Cast: 16-bit field fits uint16_t. */
        p_telemetry->distance_cm = (uint16_t) frame_bits_get(
            p_in, &bitpos, DISTANCE_BITS);
        /* Cast: 5-bit signed field fits int8_t. */
        p_telemetry->line_error  = (int8_t) frame_bits_get_signed(
            p_in, &bitpos, LINE_ERROR_BITS);
        p_telemetry->line_lost   = (0u != frame_bits_get(p_in, &bitpos,
                                                         FLAG_BITS));
        p_telemetry->crossing    = (0u != frame_bits_get(p_in, &bitpos,
                                                         FLAG_BITS));
        p_telemetry->off_track   = (0u != frame_bits_get(p_in, &bitpos,
                                                         FLAG_BITS));
        /* Cast: 9-bit field fits uint16_t. */
        p_telemetry->obstacle_cm = (uint16_t) frame_bits_get(
            p_in, &bitpos, OBSTACLE_BITS);
        /* Cast: 8-bit signed field fits int8_t. */
        p_telemetry->pitch_half_deg = (int8_t) frame_bits_get_signed(
            p_in, &bitpos, PITCH_BITS);
        /* Cast: 6-bit field fits uint8_t. */
        p_telemetry->barcode_symbol = (uint8_t) frame_bits_get(
            p_in, &bitpos, BARCODE_BITS);
        /* Cast: 8-bit field fits uint8_t. */
        p_telemetry->hump_peak_mm   = (uint8_t) frame_bits_get(
            p_in, &bitpos, HUMP_BITS);
    }

    return (b_valid);
}

/*!
 * @brief Pack a heartbeat frame (HEARTBEAT_FRAME_BYTES).
 *
 * @param[in]  uptime_s  Seconds since boot (saturates at 24 days).
 * @param[in]  rssi      WiFi signal strength in dBm.
 * @param[out] p_out     HEARTBEAT_FRAME_BYTES bytes.
 */
void
frame_pack_heartbeat (uint32_t uptime_s, int8_t rssi, uint8_t * p_out)
{
    uint16_t bitpos = 0u;

    memset(p_out, 0, HEARTBEAT_FRAME_BYTES);
    frame_bits_put(p_out, &bitpos, FRAME_VERSION, VERSION_BITS);
    frame_bits_put(p_out, &bitpos,
                   (uptime_s > UPTIME_MAX) ? UPTIME_MAX : uptime_s,
                   UPTIME_BITS);
    frame_bits_put(p_out, &bitpos, packed_to_field(rssi, RSSI_BITS),
                   RSSI_BITS);
}

/*!
 * @brief Pack an event frame (EVENT_FRAME_BYTES).
 *
 * @param[in]  event  The controller event.
 * @param[out] p_out  EVENT_FRAME_BYTES bytes.
 */
void
frame_pack_event (packed_controller_event_t event, uint8_t * p_out)
{
    uint16_t bitpos = 0u;

    memset(p_out, 0, EVENT_FRAME_BYTES);
    frame_bits_put(p_out, &bitpos, event.f.type, EVENT_TYPE_BITS);
    frame_bits_put(p_out, &bitpos, event.f.payload, EVENT_PAYLOAD_BITS);
}

/*!
 * @brief Build a command byte: command in bits 7..5, argument in 4..0.
 *
 * @param[in] command  The remote command.
 * @param[in] arg      Its argument (low 5 bits used).
 *
 * @return The command byte.
 */
uint8_t
frame_pack_command (frame_remote_cmd_t command, uint8_t arg)
{
    uint32_t cmd_bits = command;

    /* Cast: 3 bits << 5 plus 5 bits fit one byte. */
    return ((uint8_t) (((cmd_bits & CMD_MASK) << CMD_SHIFT)
                       | (arg & ARG_MASK)));
}

/*!
 * @brief Check and decode a received command byte.
 *
 * @param[in]  p_in       The payload.
 * @param[in]  length     Its length (must be COMMAND_FRAME_BYTES).
 * @param[out] p_command  The decoded command.
 *
 * @return false if the payload is not a valid command.
 */
bool
frame_unpack_command (uint8_t const * p_in, uint16_t length,
                      frame_command_t * p_command)
{
    bool b_valid = false;

    if (COMMAND_FRAME_BYTES == length)
    {
        uint32_t command = ((uint32_t) p_in[0]) >> CMD_SHIFT;   /* Cast. */
        uint32_t arg     = p_in[0] & ARG_MASK;

        b_valid = (RCMD_NONE != command) && (command < RCMD_COUNT)
                  && ((RCMD_NAV != command) || (arg < NAV_COUNT));

        if (b_valid)
        {
            p_command->f.cmd = command;
            p_command->f.arg = arg;
        }
    }

    return (b_valid);
}

/*** end of file ***/
