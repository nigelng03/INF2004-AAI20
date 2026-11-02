/*
 * packed.h - minimum-bit data representation for all application data.
 *
 * Change requirement: every application field uses only the bits its valid
 * range needs (C bit-fields or explicit masks/shifts), faults live in one shared
 * bitmask, and packed data shared between tasks or with an ISR is accessed safely.
 *
 * Sharing rules used throughout the firmware:
 *  - Each packed record below is a union of a bit-field view (.f) and one 32-bit
 *    word (.raw). A record shared between tasks has ONE writer, which builds the
 *    new value in a local copy and publishes it with a single aligned 32-bit store
 *    (packed_publish). Readers take one aligned 32-bit load (packed_read). On the
 *    RP2040 (Cortex-M0+) aligned 32-bit loads/stores are single instructions, so
 *    readers can never see a half-updated record and no read-modify-write happens
 *    on shared memory.
 *  - Data with SEVERAL writers (the fault bitmask) is only changed inside a
 *    critical section that also masks interrupts (faults.c), so a task and an
 *    ISR can never lose each other's bit updates.
 *  - ISR -> task data goes through FreeRTOS primitives (stream buffer, task
 *    notifications) built for that purpose.
 *  - MQTT frames are NOT laid out with bit-fields (their layout is compiler
 *    dependent): frame.c packs them with explicit masks and shifts, so the byte
 *    format is fixed and documented.
 *
 * Bit widths are checked at compile time with _Static_assert.
 */
#ifndef PACKED_H
#define PACKED_H

#include <stdint.h>

/* ------------------------------------------------------------------------ */
/* Enumerations sized to their number of values                              */
/* ------------------------------------------------------------------------ */

/* Vehicle controller state: 6 states -> 3 bits (max 8). */
typedef enum {
    STATE_IDLE = 0,
    STATE_CALIBRATING,
    STATE_FOLLOW,
    STATE_LOST,
    STATE_AVOID,
    STATE_STOPPED,
    STATE_COUNT
} vehicle_state_t;
#define STATE_BITS 3
_Static_assert(STATE_COUNT <= (1u << STATE_BITS), "state does not fit in 3 bits");

/* Navigation command from a barcode / MQTT: 6 values -> 3 bits. */
typedef enum {
    NAV_NONE = 0,
    NAV_LEFT,
    NAV_RIGHT,
    NAV_STRAIGHT,
    NAV_UTURN,
    NAV_STOP,
    NAV_COUNT
} nav_cmd_t;
#define NAV_BITS 3
_Static_assert(NAV_COUNT <= (1u << NAV_BITS), "nav command does not fit in 3 bits");

/* Why the car stopped: 8 reasons -> 3 bits. */
typedef enum {
    STOP_NONE = 0,
    STOP_USER,
    STOP_LINE_LOST,
    STOP_OFF_TRACK,
    STOP_STALL,
    STOP_COLLISION,
    STOP_BARCODE,
    STOP_BYPASS_FAILED,
    STOP_COUNT
} stop_reason_t;
#define STOP_BITS 3
_Static_assert(STOP_COUNT <= (1u << STOP_BITS), "stop reason does not fit in 3 bits");

/* Motion command mode: 4 values -> 2 bits. */
typedef enum {
    MOTION_STOP = 0,
    MOTION_SPEED,      /* closed-loop wheel speeds in mm/s            */
    MOTION_DUTY,       /* open-loop duty in percent (motor check)     */
    MOTION_COUNT
} motion_mode_t;
#define MOTION_MODE_BITS 2
_Static_assert(MOTION_COUNT <= (1u << MOTION_MODE_BITS), "motion mode does not fit in 2 bits");

/* ------------------------------------------------------------------------ */
/* Fault bitmask: one bit per fault, shared by every task (see faults.c)     */
/* ------------------------------------------------------------------------ */
typedef enum {
    FAULT_MOTOR_STALL   = 1u << 0,   /* a wheel is driven but not turning   */
    FAULT_ENCODER       = 1u << 1,   /* encoder counts implausible           */
    FAULT_IMU           = 1u << 2,   /* IMU missing or reads failing         */
    FAULT_NO_ECHO       = 1u << 3,   /* ultrasonic gives no echo             */
    FAULT_WIFI_LOST     = 1u << 4,   /* WiFi not connected                   */
    FAULT_MQTT_LOST     = 1u << 5,   /* MQTT broker not connected            */
    FAULT_LINE_LOST     = 1u << 6,   /* line not seen                        */
    FAULT_OFF_TRACK     = 1u << 7,   /* no surface under the IR sensors      */
} fault_bit_t;
#define FAULT_BITS 8
typedef uint8_t fault_mask_t;        /* exactly 8 faults -> 8 bits */

/* ------------------------------------------------------------------------ */
/* Packed records: bit-field view + one 32-bit word                          */
/* ------------------------------------------------------------------------ */

/* Motion command (controller -> motion task queue): 23 of 32 bits used.
 * Speeds: -1023..+1023 mm/s (top speed measured ~2400 counts/s; even at
 * 0.4 mm/count that is < 1000 mm/s) -> 11 bits signed. Duty: -100..+100 % fits
 * the same field. */
typedef union {
    struct {
        int32_t  left       : 11;    /* mm/s (SPEED) or % (DUTY)             */
        int32_t  right      : 11;
        uint32_t mode       : MOTION_MODE_BITS;
        uint32_t reserved   : 8;
    } f;
    uint32_t raw;
} motion_cmd_t;
_Static_assert(sizeof(motion_cmd_t) == 4, "motion_cmd_t must be one word");

/* Motion status (motion task -> everyone). 32 bits.
 * Measured speeds -1023..+1023 mm/s -> 11 bits signed each. Stall flags 1 bit
 * each. Distance is a separate counter (needs 32 bits: see motion.h). */
typedef union {
    struct {
        int32_t  left_mm_s  : 11;
        int32_t  right_mm_s : 11;
        uint32_t left_stall : 1;
        uint32_t right_stall: 1;
        uint32_t calibrated : 1;     /* mm/count + track width measured      */
        uint32_t reserved   : 7;
    } f;
    uint32_t raw;
} motion_status_t;
_Static_assert(sizeof(motion_status_t) == 4, "motion_status_t must be one word");

/* Line status (line task -> controller). 30 bits.
 * Blackness of each IR sensor quantised to 0..15 -> 4 bits each (the analog
 * reading is noisy to roughly 1/16 of full scale anyway). Steering error
 * -15..+15 (+ = line to the LEFT) -> 5 bits signed. */
typedef union {
    struct {
        uint32_t edge       : 4;     /* right line sensor blackness 0..15    */
        uint32_t center     : 4;     /* middle line sensor                   */
        uint32_t outer      : 4;     /* L-bracket barcode sensor             */
        int32_t  error      : 5;     /* -15..+15, valid only if !lost        */
        uint32_t lost       : 1;     /* line not seen for STRADDLE_BLIND_MS  */
        uint32_t last_side  : 1;     /* 1 = line last seen on the LEFT       */
        uint32_t crossing   : 1;     /* both line sensors black              */
        uint32_t junction   : 1;     /* one-shot: junction confirmed         */
        uint32_t off_track  : 1;     /* every sensor dark for OFF_TRACK_MS   */
        uint32_t calibrated : 1;
        uint32_t seq        : 8;     /* increments each update (0..255 wrap) */
        uint32_t reserved   : 1;
    } f;
    uint32_t raw;
} line_status_t;
_Static_assert(sizeof(line_status_t) == 4, "line_status_t must be one word");

/* Decoded barcode (barcode task -> controller). 24 bits.
 * Code 39 has 44 symbols -> 6-bit index per character. The track uses one
 * character between the * start/stop marks; up to 3 are kept -> 18 bits +
 * 2-bit length + 3-bit nav command + 1-bit valid. */
typedef union {
    struct {
        uint32_t c0         : 6;     /* Code 39 symbol index 0..43           */
        uint32_t c1         : 6;
        uint32_t c2         : 6;
        uint32_t length     : 2;     /* 0..3 characters                      */
        uint32_t command    : NAV_BITS;
        uint32_t valid      : 1;
        uint32_t reserved   : 8;
    } f;
    uint32_t raw;
} barcode_result_t;
_Static_assert(sizeof(barcode_result_t) == 4, "barcode_result_t must be one word");

/* Obstacle status (scanner task -> controller). 10 bits.
 * Distance 0..511 cm (ultrasonic range ~400 cm) -> 9 bits; 511 = no echo. */
typedef union {
    struct {
        uint32_t distance_cm: 9;
        uint32_t blocked    : 1;
        uint32_t seq        : 8;
        uint32_t reserved   : 14;
    } f;
    uint32_t raw;
} obstacle_status_t;
_Static_assert(sizeof(obstacle_status_t) == 4, "obstacle_status_t must be one word");
#define DISTANCE_NONE_CM 511u

/* Obstacle profile from a servo scan. 28 bits.
 * Width / distance 0..255 cm -> 8 bits. Edge angles -45..+45 deg in 5-deg steps
 * -> index 0..18 -> 5 bits. The chosen side (more clearance) -> 1 bit; the raw
 * clearances are only needed inside the scan and are not stored. */
typedef union {
    struct {
        uint32_t distance_cm: 8;
        uint32_t width_cm   : 8;
        uint32_t left_edge  : 5;     /* (angle + 45) / 5                     */
        uint32_t right_edge : 5;
        uint32_t side_left  : 1;     /* 1 = bypass on the left               */
        uint32_t valid      : 1;
        uint32_t reserved   : 4;
    } f;
    uint32_t raw;
} obstacle_profile_t;
_Static_assert(sizeof(obstacle_profile_t) == 4, "obstacle_profile_t must be one word");

/* Hump measurement (IMU task -> controller). 24 bits.
 * Peak height 0..255 mm -> 8 bits; length 0..1023 mm in 4 mm steps -> 8 bits
 * (0..1020 mm); max pitch 0..63 deg -> 6 bits. */
typedef union {
    struct {
        uint32_t peak_mm    : 8;
        uint32_t length_4mm : 8;
        uint32_t max_pitch  : 6;
        uint32_t valid      : 1;
        uint32_t reserved   : 9;
    } f;
    uint32_t raw;
} hump_result_t;
_Static_assert(sizeof(hump_result_t) == 4, "hump_result_t must be one word");

/* IMU status (IMU task -> everyone). 32 bits.
 * Pitch -64.0..+63.5 deg in 0.5-deg steps -> 8 bits signed. Yaw rate
 * -512..+511 deg/s -> 10 bits signed. |a| 0..7.9 g in 1/16 g -> 7 bits. */
typedef union {
    struct {
        int32_t  pitch_half_deg : 8;
        int32_t  yaw_rate_dps   : 10;
        uint32_t accel_16th_g   : 7;
        uint32_t available      : 1;
        uint32_t on_ramp        : 1;
        uint32_t reserved       : 5;
    } f;
    uint32_t raw;
} imu_status_t;
_Static_assert(sizeof(imu_status_t) == 4, "imu_status_t must be one word");

/* Controller event message (any task / ISR -> controller queue). 32 bits.
 * 4-bit event type + 28-bit payload (holds any of the packed records' low bits). */
typedef enum {
    EVT_NONE = 0,
    EVT_BARCODE,        /* payload = barcode_result_t.raw (24 bits)   */
    EVT_HUMP,           /* payload = hump_result_t.raw (23 bits)      */
    EVT_COLLISION,      /* payload = |a| in 1/16 g (7 bits)            */
    EVT_REMOTE_CMD,     /* payload = remote command (see frame.h)      */
    EVT_JUNCTION,       /* payload = 0 (line task confirmed a junction) */
    EVT_COUNT
} event_type_t;
#define EVENT_TYPE_BITS 4
_Static_assert(EVT_COUNT <= (1u << EVENT_TYPE_BITS), "event type does not fit in 4 bits");

typedef union {
    struct {
        uint32_t type       : EVENT_TYPE_BITS;
        uint32_t payload    : 28;
    } f;
    uint32_t raw;
} controller_event_t;
_Static_assert(sizeof(controller_event_t) == 4, "controller_event_t must be one word");

/* Controller status (controller task -> telemetry). 25 bits.
 * Last barcode symbol: Code 39 index 0..43, 63 = none -> 6 bits. Last hump
 * height 0..255 mm -> 8 bits. */
typedef union {
    struct {
        uint32_t state          : STATE_BITS;
        uint32_t stop_reason    : STOP_BITS;
        uint32_t pending_nav    : NAV_BITS;
        uint32_t last_barcode   : 6;
        uint32_t last_hump_mm   : 8;
        uint32_t obstacle_pause : 1;
        uint32_t crossing_hold  : 1;
        uint32_t reserved       : 7;
    } f;
    uint32_t raw;
} controller_status_t;
_Static_assert(sizeof(controller_status_t) == 4, "controller_status_t must be one word");

/* ------------------------------------------------------------------------ */
/* Single-word publish / read for records with ONE writer                    */
/* ------------------------------------------------------------------------ */
static inline void packed_publish(volatile uint32_t *shared, uint32_t value) {
    *shared = value;                 /* one aligned 32-bit store: atomic */
}

static inline uint32_t packed_read(const volatile uint32_t *shared) {
    return *shared;                  /* one aligned 32-bit load: atomic */
}

/* Saturating helpers used when quantising into a field. */
static inline int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

#endif /* PACKED_H */
