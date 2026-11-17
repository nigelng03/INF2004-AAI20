/** @file imu.c
 *
 * @brief Buddy 4: IMU detection, pitch, roll, yaw rate, collisions, humps
 * (pitch: under both wheels) and side ramps (roll: under one wheel).
 *
 * Register values are from the ST LSM303DLHC and LSM303D datasheets and the
 * InvenSense MPU-6000/6050 register map.
 */

#include <math.h>
#include <stddef.h>
#include "imu.h"
#include "FreeRTOS.h"
#include "task.h"
#include "config.h"
#include "controller.h"
#include "faults.h"
#include "hump.h"
#include "motion.h"
#include "soft_i2c.h"

#define RAD2DEG            57.29578f
#define AXES               3u
#define MG_PER_GAUSS       1000.0f
#define TENTHS_PER_DEG     10.0f
#define FULL_TURN_DEG      360.0f
#define HEADING_10TH_MAX   3599
#define MG_MIN             (-32768)
#define MG_MAX             32767
#define AXIS_BYTES         6u
#define REG_AUTO_INC       0x80u     /* LSM303: auto-increment address. */
#define FAILURES_RETRY     25u       /* ~0.5 s of failed reads.         */
#define ZERO_SAMPLES       25u
#define SPEED_HALF         0.5f
#define MS_PER_S           1000.0f
#define MM_S2_PER_G        9810.0f
#define ACCEL_SMOOTH       0.3f
#define YAW_SMOOTH         0.2f
#define WRAP_OFFSET_DEG    540.0f
#define DEGREES_PER_TURN   360.0f
#define HALF_TURN_DEG      180.0f
#define SIXTEENTHS         16.0f
#define HALF_DEG_PER_DEG   2.0f
#define PITCH_FIELD_MIN    (-128)
#define PITCH_FIELD_MAX    127
#define TENTHS             10.0f
#define TILT_FIELD_MIN     (-512)
#define TILT_FIELD_MAX     511
#define LIFT_FIELD_MAX     511
#define YAW_FIELD_MIN      (-512)
#define YAW_FIELD_MAX      511
#define ACCEL_FIELD_MAX    127
#define INT16_SPAN         65536
#define INT16_TOP          32768
#define DLHC_ACCEL_ADDR    0x19u
#define DLHC_MAG_ADDR      0x1Eu
#define DLHC_ACCEL_SCALE   0.002f    /* g per LSB, 12-bit, +-4 g.       */
#define DLHC_SHIFT_DIV     16.0f     /* Left-justified 12-bit samples.  */
#define DLHC_MAG_XY_GAUSS  1100.0f   /* LSB per gauss, +-1.3 gauss.     */
#define DLHC_MAG_Z_GAUSS   980.0f
#define LSM303D_ID         0x49u
#define LSM303D_ACCEL_SCALE 0.000122f
#define LSM303D_MAG_SCALE  0.000160f
#define MPU_ACCEL_LSB_G    8192.0f   /* +-4 g.                          */
#define IMU_STACK_WORDS    1024u
#define IMU_LOG_SAMPLES    300u      /* 300 x 20 ms = 6 s.              */

/* Which chip was found: 4 values -> 2 bits. */
typedef enum
{
    CHIP_NONE = 0,
    CHIP_LSM303DLHC,
    CHIP_LSM303D,
    CHIP_MPU6050
} imu_chip_t;

/* One register write in a chip's start-up list. */
typedef struct
{
    uint8_t reg;
    uint8_t value;
} imu_reg_write_t;

/* Filter state of the IMU task. */
typedef struct
{
    hump_detector_t hump;
    hump_lift_t     lift;
    hump_steady_t   steady;
    float32_t       pitch;
    float32_t       offset;
    float32_t       roll;
    float32_t       roll_offset;
    float32_t       yaw_rate;
    float32_t       last_heading;
    float32_t       last_speed;      /* mm/s from the encoders.   */
    float32_t       lin_accel;       /* mm/s^2 from the encoders. */
    bool            have_heading;
    uint8_t         failures;
} imu_state_t;

static volatile uint32_t g_status;           /* packed_imu_status_t.   */
static volatile uint32_t g_tilt;             /* packed_imu_tilt_t.     */
static volatile bool     gb_log_requested;
static volatile uint32_t g_log_count;        /* Samples in the log.    */
static uint32_t          g_log_tilt[IMU_LOG_SAMPLES];   /* Tilt words. */
static int16_t           g_log_counts[IMU_LOG_SAMPLES]; /* Counts.     */
static bool              gb_logging;         /* IMU task only.         */
static int32_t           g_log_origin;       /* IMU task only.         */
static volatile bool     gb_zero_requested;
static imu_chip_t        g_chip;
static uint8_t           g_address;

static bool      imu_detect(void);
static bool      imu_read_sensors(float32_t * p_accel, float32_t * p_mag,
                                  bool * p_b_mag_ok);
static float32_t imu_accel_pitch(float32_t const * p_accel,
                                 float32_t lin_accel_g);
static float32_t imu_accel_roll(float32_t const * p_accel);
static float32_t imu_track_mm(void);
static float32_t imu_heading(float32_t const * p_mag);
static void      imu_publish_heading(float32_t const * p_mag);

/* Last compass reading in milligauss, for the console 'm' check only
 * (diagnostics: each axis is one atomic 16-bit store).
 */
static volatile int16_t g_mag_mg[AXES];
static volatile bool    gb_mag_seen;
static volatile uint32_t g_heading;      /* packed_imu_heading_t. */
static void      imu_post(packed_event_type_t type, uint32_t payload);
static int32_t   imu_to_i16(uint32_t low, uint32_t high);
static void      imu_zero(imu_state_t * p_state, float32_t raw_pitch,
                          float32_t raw_roll, TickType_t * p_last_wake);
static void      imu_process(imu_state_t * p_state,
                             float32_t const * p_accel,
                             float32_t const * p_mag, bool b_mag_ok,
                             float32_t raw_pitch, float32_t raw_roll);
static void      imu_log_sample(uint32_t tilt_raw);
static void      imu_task(void * p_arg);

/*!
 * @brief Set up the software I2C bus and look for an IMU.
 */
void
imu_init (void)
{
    soft_i2c_init(IMU_SDA_GP, IMU_SCL_GP, IMU_I2C_KHZ);
    (void) imu_detect();
}

/*!
 * @brief Start the IMU task.
 */
void
imu_start_task (void)
{
    BaseType_t result = xTaskCreate(imu_task, "imu", IMU_STACK_WORDS, NULL,
                                    PRIO_IMU, NULL);

    configASSERT(pdPASS == result);
}

/*!
 * @brief The latest published IMU status.
 *
 * @return The packed status (pitch and yaw are two's complement fields).
 */
packed_imu_status_t
imu_get_status (void)
{
    packed_imu_status_t status;

    status.raw = packed_read(&g_status);

    return (status);
}

/*!
 * @brief The latest pitch, roll and one-wheel lift in tenths.
 *
 * @return The packed tilt (pitch and roll are two's complement fields).
 */
packed_imu_tilt_t
imu_get_tilt (void)
{
    packed_imu_tilt_t tilt = { .raw = packed_read(&g_tilt) };

    return (tilt);
}

/*!
 * @brief Compass heading for turns, corrected for the car's own magnets
 * (MAG_CENTRE_* / MAG_RADIUS_*): 0..360 deg, clockwise seen from above.
 *
 * @param[out] p_deg  The heading.
 *
 * @return false if the compass has not been read yet.
 */
bool
imu_heading_deg (float32_t * p_deg)
{
    packed_imu_heading_t heading = { .raw = packed_read(&g_heading) };

    /* Cast: tenths of a degree, 12 bits. */
    *p_deg = (float32_t) heading.f.heading_10th / TENTHS_PER_DEG;

    return (0u != heading.f.valid);
}

/*!
 * @brief Work out and publish the corrected heading from one reading.
 *
 * @param[in] p_mag  AXES compass values in gauss.
 */
static void
imu_publish_heading (float32_t const * p_mag)
{
    packed_imu_heading_t heading = { .raw = 0u };
    /* Sensor x is the car's side axis, -y its forward axis (config.h). */
    float32_t const side    = ((p_mag[0] * MG_PER_GAUSS) - MAG_CENTRE_X_MG)
                              / MAG_RADIUS_X_MG;
    float32_t const forward = -((p_mag[1] * MG_PER_GAUSS) - MAG_CENTRE_Y_MG)
                              / MAG_RADIUS_Y_MG;
    float32_t       degrees = atan2f(side, forward) * RAD2DEG;

    degrees = (degrees < 0.0f) ? (degrees + FULL_TURN_DEG) : degrees;
    /* Cast: 0..3599 tenths fit the 12-bit field. */
    heading.f.heading_10th = (uint32_t) packed_clamp_i32(
        (int32_t) (degrees * TENTHS_PER_DEG), 0, HEADING_10TH_MAX);
    heading.f.valid        = 1u;
    packed_publish(&g_heading, heading.raw);
}

/*!
 * @brief The last compass reading (console check of the heading).
 *
 * @param[out] p_mg  AXES values in milligauss (x, y, z of the sensor).
 *
 * @return false if the compass has not been read yet.
 */
bool
imu_get_mag_mg (int16_t * p_mg)
{
    for (uint32_t axis = 0u; axis < AXES; axis++)
    {
        p_mg[axis] = g_mag_mg[axis];
    }

    return (gb_mag_seen);
}

/*!
 * @brief Zero the pitch (the car must be still on flat ground).
 */
void
imu_request_zero (void)
{
    gb_zero_requested = true;
}

/*!
 * @brief Find a supported IMU and configure it.
 *
 * @return true if one was found.
 */
static bool
imu_detect (void)
{
    static uint8_t const         lsm303d_addresses[] = {0x1Eu, 0x1Du};
    static uint8_t const         mpu_addresses[]     = {0x68u, 0x69u};
    static imu_reg_write_t const lsm303d_setup[]     =
    {
        {0x20u, 0x57u},     /* Accel 50 Hz, XYZ on.      */
        {0x21u, 0x08u},     /* +-4 g.                    */
        {0x24u, 0x70u},     /* Compass high-res, 50 Hz.  */
        {0x25u, 0x20u},     /* +-4 gauss.                */
        {0x26u, 0x00u}      /* Continuous conversion.    */
    };
    static imu_reg_write_t const mpu_setup[]         =
    {
        {0x6Bu, 0x00u},     /* Wake up.                  */
        {0x1Au, 0x03u},     /* Low-pass filter 44 Hz.    */
        {0x1Cu, 0x08u}      /* +-4 g.                    */
    };
    uint8_t chip_id = 0u;

    g_chip = CHIP_NONE;

    for (uint32_t index = 0u; (CHIP_NONE == g_chip)
         && (index < sizeof(lsm303d_addresses)); index++)
    {
        uint8_t address = lsm303d_addresses[index];

        if ((soft_i2c_read_regs(address, 0x0Fu, &chip_id, 1u))
            && (LSM303D_ID == chip_id))
        {
            g_chip    = CHIP_LSM303D;
            g_address = address;

            for (uint32_t step = 0u;
                 step < (sizeof(lsm303d_setup) / sizeof(lsm303d_setup[0]));
                 step++)
            {
                (void) soft_i2c_write_reg(address, lsm303d_setup[step].reg,
                                          lsm303d_setup[step].value);
            }
        }
    }

    if ((CHIP_NONE == g_chip) && (soft_i2c_probe(DLHC_ACCEL_ADDR)))
    {
        g_chip    = CHIP_LSM303DLHC;
        g_address = DLHC_ACCEL_ADDR;
        (void) soft_i2c_write_reg(DLHC_ACCEL_ADDR, 0x20u, 0x57u); /* 100 Hz. */
        (void) soft_i2c_write_reg(DLHC_ACCEL_ADDR, 0x23u, 0x18u); /* +-4 g. */
        (void) soft_i2c_write_reg(DLHC_MAG_ADDR, 0x00u, 0x14u);   /* 30 Hz. */
        (void) soft_i2c_write_reg(DLHC_MAG_ADDR, 0x01u, 0x20u);   /* 1.3 G. */
        (void) soft_i2c_write_reg(DLHC_MAG_ADDR, 0x02u, 0x00u);   /* Cont. */
    }

    for (uint32_t index = 0u; (CHIP_NONE == g_chip)
         && (index < sizeof(mpu_addresses)); index++)
    {
        uint8_t address = mpu_addresses[index];

        if (soft_i2c_probe(address))
        {
            g_chip    = CHIP_MPU6050;
            g_address = address;

            for (uint32_t step = 0u;
                 step < (sizeof(mpu_setup) / sizeof(mpu_setup[0])); step++)
            {
                (void) soft_i2c_write_reg(address, mpu_setup[step].reg,
                                          mpu_setup[step].value);
            }
        }
    }

    return (CHIP_NONE != g_chip);
}

/*!
 * @brief Read acceleration (g) and, where the chip has one, the compass.
 *
 * @param[out] p_accel     3 values in g, scaled by IMU_ACCEL_SCALE.
 * @param[out] p_mag       3 values in gauss (zero if there is no compass).
 * @param[out] p_b_mag_ok  true if the compass was read.
 *
 * @return false if the accelerometer read failed.
 */
static bool
imu_read_sensors (float32_t * p_accel, float32_t * p_mag, bool * p_b_mag_ok)
{
    uint8_t bytes[AXIS_BYTES];
    bool    b_ok = false;

    *p_b_mag_ok = false;

    for (uint32_t axis = 0u; axis < AXES; axis++)
    {
        p_mag[axis] = 0.0f;
    }

    if (CHIP_LSM303DLHC == g_chip)
    {
        b_ok = soft_i2c_read_regs(DLHC_ACCEL_ADDR, 0x28u | REG_AUTO_INC,
                                  bytes, AXIS_BYTES);

        for (uint32_t axis = 0u; b_ok && (axis < AXES); axis++)
        {
            /* Little-endian, left-justified 12-bit: floor(raw / 16). */
            float32_t raw = imu_to_i16(bytes[2u * axis],
                                       bytes[(2u * axis) + 1u]);

            p_accel[axis] = floorf(raw / DLHC_SHIFT_DIV) * DLHC_ACCEL_SCALE;
        }

        /* Compass: X, Z, Y, each big-endian. */
        if (b_ok && (soft_i2c_read_regs(DLHC_MAG_ADDR, 0x03u, bytes,
                                        AXIS_BYTES)))
        {
            float32_t mag_x = imu_to_i16(bytes[1], bytes[0]);
            float32_t mag_z = imu_to_i16(bytes[3], bytes[2]);
            float32_t mag_y = imu_to_i16(bytes[5], bytes[4]);

            p_mag[0]    = mag_x / DLHC_MAG_XY_GAUSS;
            p_mag[1]    = mag_y / DLHC_MAG_XY_GAUSS;
            p_mag[2]    = mag_z / DLHC_MAG_Z_GAUSS;
            *p_b_mag_ok = true;
        }
    }
    else if (CHIP_LSM303D == g_chip)
    {
        b_ok = soft_i2c_read_regs(g_address, 0x28u | REG_AUTO_INC, bytes,
                                  AXIS_BYTES);

        for (uint32_t axis = 0u; b_ok && (axis < AXES); axis++)
        {
            float32_t raw = imu_to_i16(bytes[2u * axis],
                                       bytes[(2u * axis) + 1u]);

            p_accel[axis] = raw * LSM303D_ACCEL_SCALE;
        }

        if (b_ok && (soft_i2c_read_regs(g_address, 0x08u | REG_AUTO_INC,
                                        bytes, AXIS_BYTES)))
        {
            for (uint32_t axis = 0u; axis < AXES; axis++)
            {
                float32_t raw = imu_to_i16(bytes[2u * axis],
                                           bytes[(2u * axis) + 1u]);

                p_mag[axis] = raw * LSM303D_MAG_SCALE;
            }

            *p_b_mag_ok = true;
        }
    }
    else if (CHIP_MPU6050 == g_chip)
    {
        b_ok = soft_i2c_read_regs(g_address, 0x3Bu, bytes, AXIS_BYTES);

        for (uint32_t axis = 0u; b_ok && (axis < AXES); axis++)
        {
            /* Big-endian. */
            float32_t raw = imu_to_i16(bytes[(2u * axis) + 1u],
                                       bytes[2u * axis]);

            p_accel[axis] = raw / MPU_ACCEL_LSB_G;
        }
    }
    else
    {
        b_ok = false;               /* No chip found. */
    }

    for (uint32_t axis = 0u; b_ok && (axis < AXES); axis++)
    {
        p_accel[axis] *= IMU_ACCEL_SCALE;       /* Module gain error. */
    }

    return (b_ok);
}

/*!
 * @brief Pitch from gravity.
 *
 * The accelerometer also feels the car's own forward acceleration
 * (speeding up reads like nose-up), so that part, measured by the wheel
 * encoders, is subtracted first.
 *
 * @param[in] p_accel      3 acceleration values in g.
 * @param[in] lin_accel_g  The car's forward acceleration in g.
 *
 * @return Pitch in degrees (+ = nose up).
 */
static float32_t
imu_accel_pitch (float32_t const * p_accel, float32_t lin_accel_g)
{
    float32_t forward = (p_accel[IMU_FORWARD_AXIS] * IMU_FORWARD_SIGN)
                        - lin_accel_g;
    float32_t upward  = p_accel[IMU_UP_AXIS] * IMU_UP_SIGN;

    return (atan2f(forward, upward) * RAD2DEG);
}

/*!
 * @brief Start recording the tilt for the next 6 s (the test drive calls
 * this, so a run without USB can be read back afterwards).
 */
void
imu_start_log (void)
{
    gb_log_requested = true;
}

/*!
 * @brief Copy the last tilt recording.
 *
 * @param[out] p_tilt     packed_imu_tilt_t words, one per 20 ms.
 * @param[out] p_counts   Wheel counts moved (average of both) per sample.
 * @param[in]  max_count  Room in both arrays.
 *
 * @return The number of samples copied.
 */
uint32_t
imu_get_log (uint32_t * p_tilt, int16_t * p_counts, uint32_t max_count)
{
    uint32_t count = g_log_count;

    if (count > max_count)
    {
        count = max_count;
    }

    for (uint32_t index = 0u; index < count; index++)
    {
        p_tilt[index]   = g_log_tilt[index];
        p_counts[index] = g_log_counts[index];
    }

    return (count);
}

/*!
 * @brief Sideways tilt from the accelerometer (sign: which wheel is up).
 *
 * @param[in] p_accel  3 acceleration values in g.
 *
 * @return Roll in degrees.
 */
static float32_t
imu_accel_roll (float32_t const * p_accel)
{
    uint32_t side = AXES - IMU_FORWARD_AXIS - IMU_UP_AXIS; /* Third axis. */

    return (atan2f(p_accel[side], p_accel[IMU_UP_AXIS] * IMU_UP_SIGN)
            * RAD2DEG);
}

/*!
 * @brief The wheel track used for the one-wheel lift.
 *
 * @return HUMP_TRACK_MM if set, otherwise the track width measured by the
 *         motion calibration (DEFAULT_TRACK_WIDTH_MM until then).
 */
static float32_t
imu_track_mm (void)
{
    float32_t mm_per_count;
    float32_t track_mm;

    motion_get_calibration(&mm_per_count, &track_mm);

    return ((HUMP_TRACK_MM > 0.0f) ? HUMP_TRACK_MM : track_mm);
}

/*!
 * @brief Compass heading in the car's horizontal plane.
 *
 * @param[in] p_mag  3 compass values.
 *
 * @return Heading in degrees.
 */
static float32_t
imu_heading (float32_t const * p_mag)
{
    uint32_t side = AXES - IMU_FORWARD_AXIS - IMU_UP_AXIS; /* Third axis. */

    return (atan2f(p_mag[side], p_mag[IMU_FORWARD_AXIS] * IMU_FORWARD_SIGN)
            * RAD2DEG);
}

/*!
 * @brief Post an event to the controller.
 *
 * @param[in] type     The event type.
 * @param[in] payload  The payload (only the low 28 bits are kept).
 */
static void
imu_post (packed_event_type_t type, uint32_t payload)
{
    packed_controller_event_t event = { .raw = 0u };

    event.f.type    = type;
    event.f.payload = payload & EVENT_PAYLOAD_MASK;
    (void) controller_post_event(event);
}

/*!
 * @brief Combine two bytes into a signed 16-bit reading.
 *
 * @param[in] low   The low byte.
 * @param[in] high  The high byte.
 *
 * @return -32768..32767.
 */
static int32_t
imu_to_i16 (uint32_t low, uint32_t high)
{
    /* Cast: the 16-bit word is below 65536, so it fits int32_t. */
    int32_t value = (int32_t) ((high << 8u) | low);

    if (value >= INT16_TOP)
    {
        value -= INT16_SPAN;
    }

    return (value);
}

/*!
 * @brief Average 25 still samples as the new zero pitch and roll.
 *
 * @param[in,out] p_state      The filter state.
 * @param[in]     raw_pitch    Fallback if no sample could be read.
 * @param[in]     raw_roll     Fallback if no sample could be read.
 * @param[out]    p_last_wake  Restarted, so the task does not "catch up".
 */
static void
imu_zero (imu_state_t * p_state, float32_t raw_pitch, float32_t raw_roll,
          TickType_t * p_last_wake)
{
    float32_t accel[AXES];
    float32_t mag[AXES];
    bool      b_mag_ok;
    float32_t sum      = 0.0f;
    float32_t roll_sum = 0.0f;
    uint32_t  count    = 0u;

    for (uint32_t sample = 0u; sample < ZERO_SAMPLES; sample++)
    {
        if (imu_read_sensors(accel, mag, &b_mag_ok))
        {
            sum      += imu_accel_pitch(accel, 0.0f); /* Still: no fix. */
            roll_sum += imu_accel_roll(accel);
            count++;
        }

        vTaskDelay(pdMS_TO_TICKS(IMU_PERIOD_MS));
    }

    p_state->offset      = (0u != count) ? (sum / count) : raw_pitch;
    p_state->roll_offset = (0u != count) ? (roll_sum / count) : raw_roll;
    p_state->pitch       = 0.0f;
    p_state->roll        = 0.0f;
    gb_zero_requested = false;
    *p_last_wake      = xTaskGetTickCount();
}

/*!
 * @brief One normal sample: pitch, roll, yaw rate, collision, humps,
 * publish.
 *
 * @param[in,out] p_state    The filter state.
 * @param[in]     p_accel    3 acceleration values in g.
 * @param[in]     p_mag      3 compass values.
 * @param[in]     b_mag_ok   true if the compass was read.
 * @param[in]     raw_pitch  Pitch from this sample, before zeroing.
 * @param[in]     raw_roll   Roll from this sample, before zeroing.
 */
static void
imu_process (imu_state_t * p_state, float32_t const * p_accel,
             float32_t const * p_mag, bool b_mag_ok, float32_t raw_pitch,
             float32_t raw_roll)
{
    packed_imu_status_t  status = { .raw = 0u };
    packed_imu_tilt_t    tilt   = { .raw = 0u };
    packed_hump_result_t hump;
    float32_t            g_total;
    float32_t            lift_mm;
    float32_t            shake;
    bool                 b_steady;
    /* Cast: tick count in ms (1 ms ticks); wraps after 49 days. */
    uint32_t             now_ms = (uint32_t) (xTaskGetTickCount()
                                              * portTICK_PERIOD_MS);

    p_state->pitch += IMU_PITCH_FILTER
                      * ((raw_pitch - p_state->offset) - p_state->pitch);
    p_state->roll  += IMU_PITCH_FILTER
                      * ((raw_roll - p_state->roll_offset) - p_state->roll);
    lift_mm         = hump_lift_mm(hump_steady_update(&p_state->steady,
                                                      p_state->roll, &shake),
                                   imu_track_mm());
    b_steady        = (shake < HUMP_STEADY_DEG);

    if (b_mag_ok)
    {
        float32_t heading = imu_heading(p_mag);

        if (p_state->have_heading)
        {
            float32_t change = fmodf((heading - p_state->last_heading)
                                     + WRAP_OFFSET_DEG, DEGREES_PER_TURN)
                               - HALF_TURN_DEG;

            p_state->yaw_rate += YAW_SMOOTH
                                 * (((change * MS_PER_S) / IMU_PERIOD_MS)
                                    - p_state->yaw_rate);
        }

        p_state->last_heading = heading;
        p_state->have_heading = true;
    }

    g_total = sqrtf((p_accel[0] * p_accel[0]) + (p_accel[1] * p_accel[1])
                    + (p_accel[2] * p_accel[2]));

    if (g_total >= COLLISION_G)
    {
        /* Casts: |a| in 1/16 g, clamped to the 7-bit range. */
        imu_post(EVT_COLLISION, (uint32_t) packed_clamp_i32(
            (int32_t) (g_total * SIXTEENTHS), 0, ACCEL_FIELD_MAX));
    }

    hump = hump_update(&p_state->hump, p_state->pitch, motion_distance_mm());

    if ((0u != hump.f.valid) && (hump.f.peak_mm >= HUMP_MIN_PEAK_MM)
        && ((hump.f.length_4mm * 4u) >= HUMP_MIN_LENGTH_MM))
    {
        imu_post(EVT_HUMP, hump.raw);    /* A real hump, not a blip. */
    }

    hump = hump_lift_update(&p_state->lift, lift_mm, p_state->roll,
                            motion_distance_mm(), now_ms,
                            fabsf(p_state->yaw_rate) < HUMP_MAX_YAW_DPS,
                            b_steady);

    if ((0u != hump.f.valid)
        && ((hump.f.length_4mm * 4u) >= HUMP_LIFT_MIN_LENGTH_MM))
    {
        imu_post(EVT_HUMP, hump.raw);    /* A side ramp under one wheel. */
    }

    /* Cast: rounded half degrees; clamped to the 8-bit field. */
    status.f.pitch_half_deg = packed_to_field(packed_clamp_i32(
        (int32_t) roundf(p_state->pitch * HALF_DEG_PER_DEG), PITCH_FIELD_MIN,
        PITCH_FIELD_MAX), IMU_PITCH_BITS);
    /* Cast: rounded degrees per second; clamped to the 10-bit field. */
    status.f.yaw_rate_dps   = packed_to_field(packed_clamp_i32(
        (int32_t) roundf(p_state->yaw_rate), YAW_FIELD_MIN, YAW_FIELD_MAX),
        IMU_YAW_BITS);
    /* Casts: rounded 1/16 g; clamped to the 7-bit field. */
    status.f.accel_16th_g   = (uint32_t) packed_clamp_i32(
        (int32_t) roundf(g_total * SIXTEENTHS), 0, ACCEL_FIELD_MAX);
    status.f.available      = 1u;
    status.f.on_ramp        = (fabsf(p_state->pitch) >= HUMP_START_DEG)
                              || (lift_mm >= HUMP_LIFT_START_MM);
    packed_publish(&g_status, status.raw);

    /* Cast: rounded tenths of a degree; clamped to the 10-bit field. */
    tilt.f.pitch_10th_deg = packed_to_field(packed_clamp_i32(
        (int32_t) roundf(p_state->pitch * TENTHS), TILT_FIELD_MIN,
        TILT_FIELD_MAX), IMU_TILT_BITS);
    /* Cast: rounded tenths of a degree; clamped to the 10-bit field. */
    tilt.f.roll_10th_deg  = packed_to_field(packed_clamp_i32(
        (int32_t) roundf(p_state->roll * TENTHS), TILT_FIELD_MIN,
        TILT_FIELD_MAX), IMU_TILT_BITS);
    /* Casts: rounded tenths of a mm; clamped to the 9-bit field. */
    tilt.f.lift_10th_mm   = (uint32_t) packed_clamp_i32(
        (int32_t) roundf(lift_mm * TENTHS), 0, LIFT_FIELD_MAX);
    tilt.f.steady         = b_steady ? 1u : 0u;
    packed_publish(&g_tilt, tilt.raw);
    imu_log_sample(tilt.raw);
}

/*!
 * @brief Add one sample to the tilt recording, if one is running.
 *
 * @param[in] tilt_raw  The packed_imu_tilt_t word just published.
 */
static void
imu_log_sample (uint32_t tilt_raw)
{
    int32_t left;
    int32_t right;
    int32_t moved;

    motion_get_counts(&left, &right);

    if (gb_log_requested)
    {
        gb_log_requested = false;
        g_log_count      = 0u;
        g_log_origin     = (left + right) / 2;
        gb_logging       = true;
    }

    if (gb_logging)
    {
        moved = packed_clamp_i32(((left + right) / 2) - g_log_origin,
                                 INT16_MIN, INT16_MAX);
        g_log_tilt[g_log_count]   = tilt_raw;
        /* Cast: clamped to the int16_t range just above. */
        g_log_counts[g_log_count] = (int16_t) moved;
        g_log_count++;           /* Readers only look below g_log_count. */
        gb_logging = (g_log_count < IMU_LOG_SAMPLES);
    }
}

/*!
 * @brief The IMU task: every IMU_PERIOD_MS read, filter and publish.
 *
 * @param[in] p_arg  Unused.
 */
static void
imu_task (void * p_arg)
{
    imu_state_t state =
    {
        .pitch = 0.0f, .offset = 0.0f, .roll = 0.0f, .roll_offset = 0.0f,
        .yaw_rate = 0.0f,
        .last_heading = 0.0f, .last_speed = 0.0f, .lin_accel = 0.0f,
        .have_heading = false, .failures = 0u
    };
    TickType_t  last_wake;

    (void) p_arg;
    hump_init(&state.hump, HUMP_START_DEG, HUMP_END_DEG, HUMP_SETTLE_MM);
    hump_lift_init(&state.lift, HUMP_LIFT_START_MM, HUMP_LIFT_END_MM,
                   HUMP_LIFT_SETTLE_MS, HUMP_LIFT_MIN_MS,
                   HUMP_LIFT_MIN_PEAK_MM, HUMP_LIFT_END_FRACTION);
    hump_steady_init(&state.steady, HUMP_LIFT_AVG_SAMPLES, HUMP_SHAKE_SAMPLES);
    last_wake         = xTaskGetTickCount();
    gb_zero_requested = true;

    for (;;)
    {
        float32_t accel[AXES];
        float32_t mag[AXES];
        bool      b_mag_ok = false;
        bool      b_read   = false;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_PERIOD_MS));

        if (CHIP_NONE != g_chip)
        {
            b_read = imu_read_sensors(accel, mag, &b_mag_ok);
        }

        if (!b_read)
        {
            packed_imu_status_t missing = { .raw = 0u };  /* available = 0 */

            state.failures++;

            if (state.failures >= FAILURES_RETRY)
            {
                state.failures = 0u;        /* Try to find the IMU again. */
                (void) imu_detect();
            }

            faults_set(FAULT_IMU);
            packed_publish(&g_status, missing.raw);
        }
        else
        {
            /* The car's own forward acceleration, from the encoders. */
            packed_motion_status_t motion = motion_get_status();
            float32_t speed = SPEED_HALF
                * (packed_sign_extend(motion.f.left_mm_s, SPEED_FIELD_BITS)
                   + packed_sign_extend(motion.f.right_mm_s,
                                        SPEED_FIELD_BITS));
            float32_t accel_mm_s2 = ((speed - state.last_speed) * MS_PER_S)
                                    / IMU_PERIOD_MS;
            float32_t raw_pitch;
            float32_t raw_roll = imu_accel_roll(accel);

            state.failures = 0u;
            faults_clear(FAULT_IMU);
            state.last_speed = speed;
            state.lin_accel += ACCEL_SMOOTH * (accel_mm_s2 - state.lin_accel);
            raw_pitch = imu_accel_pitch(accel, state.lin_accel / MM_S2_PER_G);

            if (gb_zero_requested)
            {
                imu_zero(&state, raw_pitch, raw_roll, &last_wake);
            }
            else
            {
                imu_process(&state, accel, mag, b_mag_ok, raw_pitch,
                            raw_roll);

                if (b_mag_ok)
                {
                    for (uint32_t axis = 0u; axis < AXES; axis++)
                    {
                        /* Cast: |field| < 32 gauss, so mG fits 16 bits. */
                        g_mag_mg[axis] = (int16_t) packed_clamp_i32(
                            (int32_t) (mag[axis] * MG_PER_GAUSS),
                            MG_MIN, MG_MAX);
                    }

                    gb_mag_seen = true;
                    imu_publish_heading(mag);
                }
            }
        }
    }
}

/*** end of file ***/
