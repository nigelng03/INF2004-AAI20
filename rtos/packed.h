/** @file packed.h
 *
 * @brief Minimum-bit data representation for all application data.
 *
 * Change requirement: every application field uses only the bits its valid
 * range needs (C bit-fields or explicit masks and shifts), faults live in one
 * shared bitmask, and packed data shared between tasks or with an ISR is
 * accessed safely.
 *
 * Sharing rules used throughout the firmware:
 *  - Each packed record below is a union of a bit-field view (.f) and one
 *    32-bit word (.raw). A record shared between tasks has ONE writer, which
 *    builds the new value in a local copy and publishes it with a single
 *    aligned 32-bit store (packed_publish). Readers take one aligned 32-bit
 *    load (packed_read). On the RP2040 (Cortex-M0+) aligned 32-bit loads and
 *    stores are single instructions, so readers never see a half-updated
 *    record and no read-modify-write happens on shared memory.
 *  - Data with SEVERAL writers (the fault bitmask) is only changed inside a
 *    critical section that also masks interrupts (faults.c), so a task and
 *    an ISR can never lose each other's bit updates.
 *  - ISR to task data goes through FreeRTOS primitives (stream buffer, task
 *    notifications) built for that purpose.
 *  - MQTT frames are NOT laid out with bit-fields (their layout is compiler
 *    dependent): frame.c packs them with explicit masks and shifts, so the
 *    byte format is fixed and documented. The .raw words below never leave
 *    the processor, so the compiler's bit order inside them does not matter.
 *  - Signed values are stored in UNSIGNED bit-fields as two's complement
 *    (BARR-C rule 5.3a forbids signed bit-fields). Write them with
 *    packed_to_field() and read them with packed_sign_extend().
 *
 * Bit widths are checked at compile time with _Static_assert (a documented
 * C11 deviation, see docs/coding_standard.md).
 */

#ifndef PACKED_H
#define PACKED_H

#include <stdint.h>

/* Floating-point type names required by BARR-C rule 5.4b. */
typedef float  float32_t;
typedef double float64_t;
_Static_assert(4u == sizeof(float32_t), "float32_t must be 32 bits");
_Static_assert(8u == sizeof(float64_t), "float64_t must be 64 bits");

/* ---------------------------------------------------------------------- */
/* Enumerations sized to their number of values                            */
/* ---------------------------------------------------------------------- */

/* Vehicle controller state: 6 states -> 3 bits (max 8). */
typedef enum
{
    STATE_IDLE = 0,
    STATE_CALIBRATING,
    STATE_FOLLOW,
    STATE_LOST,
    STATE_AVOID,
    STATE_STOPPED,
    STATE_COUNT
} packed_vehicle_state_t;
#define STATE_BITS 3u
_Static_assert(STATE_COUNT <= (1u << STATE_BITS), "state needs > 3 bits");

/* Navigation command from a barcode or MQTT: 6 values -> 3 bits. */
typedef enum
{
    NAV_NONE = 0,
    NAV_LEFT,
    NAV_RIGHT,
    NAV_STRAIGHT,
    NAV_UTURN,
    NAV_STOP,
    NAV_COUNT
} packed_nav_cmd_t;
#define NAV_BITS 3u
_Static_assert(NAV_COUNT <= (1u << NAV_BITS), "nav command needs > 3 bits");

/* Why the car stopped: 8 reasons -> 3 bits. */
typedef enum
{
    STOP_NONE = 0,
    STOP_USER,
    STOP_LINE_LOST,
    STOP_PICKED_UP,      /* Every IR sensor saw no surface: lifted off  */
                         /* the track (end of demo) or off the mat.     */
    STOP_STALL,
    STOP_COLLISION,
    STOP_BARCODE,
    STOP_BYPASS_FAILED,
    STOP_COUNT
} packed_stop_reason_t;
#define STOP_BITS 3u
_Static_assert(STOP_COUNT <= (1u << STOP_BITS), "stop reason needs > 3 bits");

/* Motion command mode: 3 values -> 2 bits. */
typedef enum
{
    MOTION_STOP = 0,
    MOTION_SPEED,        /* Closed-loop wheel speeds in mm/s.      */
    MOTION_DUTY,         /* Open-loop duty in percent (motor test). */
    MOTION_COUNT
} packed_motion_mode_t;
#define MOTION_MODE_BITS 2u
_Static_assert(MOTION_COUNT <= (1u << MOTION_MODE_BITS),
               "motion mode needs > 2 bits");

/* ---------------------------------------------------------------------- */
/* Fault bitmask: one bit per fault, shared by every task (see faults.c)   */
/* ---------------------------------------------------------------------- */
typedef enum
{
    FAULT_MOTOR_STALL = (1u << 0),   /* A wheel is driven but not turning. */
    FAULT_ENCODER     = (1u << 1),   /* Encoder counts are implausible.    */
    FAULT_IMU         = (1u << 2),   /* IMU missing or reads failing.      */
    FAULT_NO_ECHO     = (1u << 3),   /* Ultrasonic gives no echo.          */
    FAULT_WIFI_LOST   = (1u << 4),   /* WiFi not connected.                */
    FAULT_MQTT_LOST   = (1u << 5),   /* MQTT broker not connected.         */
    FAULT_LINE_LOST   = (1u << 6),   /* Line not seen.                     */
    FAULT_OFF_TRACK   = (1u << 7)    /* No surface under the IR sensors.   */
} packed_fault_bit_t;
#define FAULT_BITS 8u
typedef uint8_t packed_fault_mask_t; /* Exactly 8 faults -> 8 bits. */

/* ---------------------------------------------------------------------- */
/* Field widths of the signed values (stored as two's complement)          */
/* ---------------------------------------------------------------------- */
#define SPEED_FIELD_BITS      11u    /* -1023..+1023 mm/s or duty %.    */
#define LINE_ERROR_BITS        5u    /* -15..+15.                       */
#define IMU_PITCH_BITS         8u    /* -128..+127 half degrees.        */
#define IMU_YAW_BITS          10u    /* -512..+511 degrees per second.  */
#define SPEED_FIELD_MAX     1023
#define LINE_ERROR_MAX        15

/* ---------------------------------------------------------------------- */
/* Packed records: bit-field view + one 32-bit word                        */
/* ---------------------------------------------------------------------- */

/* Motion command (controller -> motion task queue): 24 of 32 bits used.
 * Speeds -1023..+1023 mm/s (top speed measured ~2400 counts/s; even at
 * 0.4 mm/count that is < 1000 mm/s) -> 11 bits two's complement. Duty
 * -100..+100 % fits the same field.
 */
typedef union
{
    struct
    {
        uint32_t left     : SPEED_FIELD_BITS;  /* mm/s (SPEED) or % (DUTY). */
        uint32_t right    : SPEED_FIELD_BITS;
        uint32_t mode     : MOTION_MODE_BITS;
        uint32_t reserved : 8;
    } f;
    uint32_t raw;
} packed_motion_cmd_t;
_Static_assert(4u == sizeof(packed_motion_cmd_t), "motion cmd is one word");

/* Motion status (motion task -> everyone). 25 bits used.
 * Measured speeds -1023..+1023 mm/s -> 11 bits two's complement each. Stall
 * flags 1 bit each. Distance is a separate counter (see motion.h).
 */
typedef union
{
    struct
    {
        uint32_t left_mm_s   : SPEED_FIELD_BITS;
        uint32_t right_mm_s  : SPEED_FIELD_BITS;
        uint32_t left_stall  : 1;
        uint32_t right_stall : 1;
        uint32_t calibrated  : 1;  /* mm/count + track width measured. */
        uint32_t reserved    : 7;
    } f;
    uint32_t raw;
} packed_motion_status_t;
_Static_assert(4u == sizeof(packed_motion_status_t),
               "motion status is one word");

/* Line status (line task -> controller). 31 bits used.
 * Blackness of each IR sensor quantised to 0..15 -> 4 bits each (the analog
 * reading is noisy to roughly 1/16 of full scale anyway). Steering error
 * -15..+15 (+ = line to the LEFT) -> 5 bits two's complement.
 */
typedef union
{
    struct
    {
        uint32_t edge       : 4;   /* Right line sensor blackness 0..15.  */
        uint32_t center     : 4;   /* Middle line sensor.                 */
        uint32_t outer      : 4;   /* L-bracket barcode sensor.           */
        uint32_t error      : LINE_ERROR_BITS;  /* Valid only if !lost.   */
        uint32_t lost       : 1;   /* Line not seen for STRADDLE_BLIND_MS. */
        uint32_t last_side  : 1;   /* 1 = line last seen on the LEFT.     */
        uint32_t crossing   : 1;   /* Both line sensors black.            */
        uint32_t junction   : 1;   /* One-shot: junction confirmed.       */
        uint32_t off_track  : 1;   /* Every sensor dark for OFF_TRACK_MS. */
        uint32_t calibrated : 1;
        uint32_t seq        : 8;   /* Increments each update (wraps).     */
        uint32_t dark       : 1;   /* Every sensor dark right now.        */
    } f;
    uint32_t raw;
} packed_line_status_t;
_Static_assert(4u == sizeof(packed_line_status_t), "line status is one word");

/* Decoded barcode (barcode task -> controller). 24 bits used.
 * Code 39 has 44 symbols -> 6-bit index per character. The track uses one
 * character between the * start/stop marks; up to 3 are kept -> 18 bits +
 * 2-bit length + 3-bit nav command + 1-bit valid.
 */
typedef union
{
    struct
    {
        uint32_t c0       : 6;     /* Code 39 symbol index 0..43. */
        uint32_t c1       : 6;
        uint32_t c2       : 6;
        uint32_t length   : 2;     /* 0..3 characters.            */
        uint32_t command  : NAV_BITS;
        uint32_t valid    : 1;
        uint32_t reserved : 8;
    } f;
    uint32_t raw;
} packed_barcode_result_t;
_Static_assert(4u == sizeof(packed_barcode_result_t),
               "barcode result is one word");

/* One raw barcode-sensor sample with the wheel movement since the previous
 * sample (barcode task -> telemetry -> tools/live.py). 20 bits used.
 * value: raw ADC 0..4095 -> 12 bits. d_left / d_right: wheel counts moved
 * in 2 ms, -8..+7 (about 1 at following speed) -> 4 bits two's complement.
 */
#define BARCODE_ADC_BITS      12u
#define BARCODE_DELTA_BITS     4u
#define BARCODE_DELTA_MAX      7

typedef union
{
    struct
    {
        uint32_t value    : BARCODE_ADC_BITS;
        uint32_t d_left   : BARCODE_DELTA_BITS;
        uint32_t d_right  : BARCODE_DELTA_BITS;
        uint32_t reserved : 12;
    } f;
    uint32_t raw;
} packed_barcode_raw_t;
_Static_assert(4u == sizeof(packed_barcode_raw_t),
               "barcode raw sample is one word");

/* Obstacle status (scanner task -> controller). 18 bits used.
 * Distance 0..511 cm (ultrasonic range ~400 cm) -> 9 bits; 511 = no echo.
 */
typedef union
{
    struct
    {
        uint32_t distance_cm : 9;
        uint32_t blocked     : 1;
        uint32_t seq         : 8;
        uint32_t reserved    : 14;
    } f;
    uint32_t raw;
} packed_obstacle_status_t;
_Static_assert(4u == sizeof(packed_obstacle_status_t),
               "obstacle status is one word");
#define DISTANCE_NONE_CM 511u

/* Obstacle profile from a servo scan. 28 bits used.
 * Distance / width 0..127 cm (the scan reaches 100 cm) -> 7 bits. Edge
 * angles -45..+45 deg in 5-deg steps -> index 0..18 -> 5 bits. The chosen
 * side -> 1 bit; each side too narrow to pass -> 1 bit each. 28 bits: the
 * whole profile fits an event payload.
 */
typedef union
{
    struct
    {
        uint32_t distance_cm   : 7;
        uint32_t width_cm      : 7;
        uint32_t left_edge     : 5;  /* (angle + 45) / 5. */
        uint32_t right_edge    : 5;
        uint32_t side_left     : 1;  /* 1 = bypass on the left. */
        uint32_t valid         : 1;
        uint32_t left_blocked  : 1;  /* Not enough room on the left.  */
        uint32_t right_blocked : 1;  /* Not enough room on the right. */
        uint32_t reserved      : 4;
    } f;
    uint32_t raw;
} packed_obstacle_profile_t;
_Static_assert(4u == sizeof(packed_obstacle_profile_t),
               "obstacle profile is one word");

/* Hump measurement (IMU task -> controller). 24 bits used.
 * Peak height 0..255 mm -> 8 bits; length 0..1020 mm in 4 mm steps -> 8 bits;
 * max tilt 0..63 deg -> 6 bits; one_wheel = 1 for a side ramp under one
 * wheel (measured from the roll), 0 for a hump under both (from the pitch).
 */
typedef union
{
    struct
    {
        uint32_t peak_mm    : 8;
        uint32_t length_4mm : 8;
        uint32_t max_tilt   : 6;
        uint32_t valid      : 1;
        uint32_t one_wheel  : 1;
        uint32_t reserved   : 8;
    } f;
    uint32_t raw;
} packed_hump_result_t;
_Static_assert(4u == sizeof(packed_hump_result_t), "hump result is one word");

/* IMU status (IMU task -> everyone). 27 bits used.
 * Pitch -64.0..+63.5 deg in 0.5-deg steps -> 8 bits two's complement. Yaw
 * rate -512..+511 deg/s -> 10 bits two's complement. |a| 0..7.9 g in 1/16 g
 * -> 7 bits.
 */
typedef union
{
    struct
    {
        uint32_t pitch_half_deg : IMU_PITCH_BITS;
        uint32_t yaw_rate_dps   : IMU_YAW_BITS;
        uint32_t accel_16th_g   : 7;
        uint32_t available      : 1;
        uint32_t on_ramp        : 1;
        uint32_t reserved       : 5;
    } f;
    uint32_t raw;
} packed_imu_status_t;
_Static_assert(4u == sizeof(packed_imu_status_t), "imu status is one word");

/* IMU tilt detail (IMU task -> console / tests). 30 bits used.
 * Pitch and roll -51.2..+51.1 deg in 0.1-deg steps -> 10 bits two's
 * complement each. One-wheel lift (track x tan|averaged roll|) 0..51.1 mm
 * in 0.1 mm -> 9 bits. steady = 1 bit (roll not shaking).
 */
#define IMU_TILT_BITS         10u
#define IMU_LIFT_BITS          9u

typedef union
{
    struct
    {
        uint32_t pitch_10th_deg : IMU_TILT_BITS;
        uint32_t roll_10th_deg  : IMU_TILT_BITS;
        uint32_t lift_10th_mm   : IMU_LIFT_BITS;
        uint32_t steady         : 1;
        uint32_t reserved       : 2;
    } f;
    uint32_t raw;
} packed_imu_tilt_t;
_Static_assert(4u == sizeof(packed_imu_tilt_t), "imu tilt is one word");

/* Compass heading (IMU task -> motion turns). 13 bits used.
 * 0..359.9 deg clockwise (seen from above) in 0.1 deg -> 12 bits, valid 1.
 */
#define IMU_HEADING_BITS      12u

typedef union
{
    struct
    {
        uint32_t heading_10th : IMU_HEADING_BITS;
        uint32_t valid        : 1;
        uint32_t reserved     : 19;
    } f;
    uint32_t raw;
} packed_imu_heading_t;
_Static_assert(4u == sizeof(packed_imu_heading_t),
               "imu heading is one word");

/* Controller event message (any task or ISR -> controller queue). 32 bits.
 * 4-bit event type + 28-bit payload (holds any packed record's low bits).
 */
typedef enum
{
    EVT_NONE = 0,
    EVT_BARCODE,         /* Payload = barcode result .raw (24 bits).   */
    EVT_HUMP,            /* Payload = hump result .raw (23 bits).      */
    EVT_COLLISION,       /* Payload = |a| in 1/16 g (7 bits).          */
    EVT_REMOTE_CMD,      /* Payload = remote command (see frame.h).    */
    EVT_JUNCTION,        /* Payload = 0 (line task saw a junction).    */
    EVT_TEST_DRIVE,      /* Payload = 0 (console 't': barcode test).   */
    EVT_OBSTACLE,        /* Payload = obstacle profile .raw (28 bits). */
    EVT_SCAN_TEST,       /* Payload = 0 (console 'o': scan, no moving).*/
    EVT_SERVO_TEST,      /* Payload = angle + 128 (console 'v': 8 bits).*/
    EVT_COUNT
} packed_event_type_t;
#define EVENT_TYPE_BITS 4u
#define EVENT_PAYLOAD_BITS 28u
#define EVENT_PAYLOAD_MASK 0x0FFFFFFFu
_Static_assert(EVT_COUNT <= (1u << EVENT_TYPE_BITS),
               "event type needs > 4 bits");

typedef union
{
    struct
    {
        uint32_t type    : EVENT_TYPE_BITS;
        uint32_t payload : EVENT_PAYLOAD_BITS;
    } f;
    uint32_t raw;
} packed_controller_event_t;
_Static_assert(4u == sizeof(packed_controller_event_t),
               "controller event is one word");

/* Controller status (controller task -> telemetry). 25 bits used.
 * Last barcode symbol: Code 39 index 0..43, 63 = none -> 6 bits. Highest hump
 * of the run 0..255 mm -> 8 bits.
 */
typedef union
{
    struct
    {
        uint32_t state          : STATE_BITS;
        uint32_t stop_reason    : STOP_BITS;
        uint32_t pending_nav    : NAV_BITS;
        uint32_t last_barcode   : 6;
        uint32_t max_hump_mm    : 8;  /* Highest this run. */
        uint32_t obstacle_pause : 1;
        uint32_t crossing_hold  : 1;
        uint32_t reserved       : 7;
    } f;
    uint32_t raw;
} packed_controller_status_t;
_Static_assert(4u == sizeof(packed_controller_status_t),
               "controller status is one word");

/* ---------------------------------------------------------------------- */
/* Single-word publish / read for records with ONE writer                  */
/* ---------------------------------------------------------------------- */

/*!
 * @brief Publish a packed record with one aligned 32-bit store (atomic).
 *
 * @param[out] p_shared  The shared word the readers load.
 * @param[in]  value     The complete new record.
 */
static inline void
packed_publish (volatile uint32_t * p_shared, uint32_t value)
{
    *p_shared = value;
}

/*!
 * @brief Read a packed record with one aligned 32-bit load (atomic).
 *
 * @param[in] p_shared  The shared word to read.
 *
 * @return The record's raw word.
 */
static inline uint32_t
packed_read (volatile uint32_t const * p_shared)
{
    return (*p_shared);
}

/*!
 * @brief Saturate a value into a range before quantising it into a field.
 *
 * @param[in] value  The value to limit.
 * @param[in] low    The smallest allowed value.
 * @param[in] high   The largest allowed value.
 *
 * @return value limited to low..high.
 */
static inline int32_t
packed_clamp_i32 (int32_t value, int32_t low, int32_t high)
{
    int32_t result = value;

    if (value < low)
    {
        result = low;
    }
    else if (value > high)
    {
        result = high;
    }
    else
    {
        /* Already in range. */
    }

    return (result);
}

/*!
 * @brief Two's-complement bit pattern of a signed value, cut to a field.
 *
 * @param[in] value  The signed value (must already fit the field's range).
 * @param[in] bits   The field width, 1..31.
 *
 * @return The low `bits` bits of value's two's-complement form.
 */
static inline uint32_t
packed_to_field (int32_t value, uint8_t bits)
{
    uint32_t mask = (1u << bits) - 1u;

    /* Cast: signed-to-unsigned conversion is defined (modulo 2^32). */
    return (((uint32_t) value) & mask);
}

/*!
 * @brief Read back a signed value stored by packed_to_field().
 *
 * @param[in] field  The field's bits, right-aligned.
 * @param[in] bits   The field width, 1..31.
 *
 * @return The signed value, sign-extended from bit (bits - 1).
 */
static inline int32_t
packed_sign_extend (uint32_t field, uint8_t bits)
{
    uint32_t sign  = 1u << (bits - 1u);
    uint32_t value = field & ((1u << bits) - 1u);

    /* Cast: both operands are below 2^31, so they fit int32_t exactly. */
    return (((int32_t) (value ^ sign)) - ((int32_t) sign));
}

#endif /* PACKED_H */

/*** end of file ***/
