#include "imu.h"
#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "config.h"
#include "controller.h"
#include "faults.h"
#include "hump.h"
#include "motion.h"
#include "soft_i2c.h"

#define RAD2DEG 57.29578f

typedef enum { CHIP_NONE = 0, CHIP_LSM303DLHC, CHIP_LSM303D, CHIP_MPU6050 } chip_t;   /* 2 bits */

static volatile uint32_t g_status;           /* imu_status_t, IMU task writes */
static volatile bool g_zero_requested;
static chip_t g_chip;
static uint8_t g_addr;

/* ---------------------------------------------------------------- chip access */
static bool detect(void) {
    uint8_t id;
    for (uint8_t a = 0x1E; a >= 0x1D; a--) {               /* LSM303D: ID 0x49 */
        if (si2c_read_regs(a, 0x0F, &id, 1) && id == 0x49) {
            g_chip = CHIP_LSM303D; g_addr = a;
            si2c_write_reg(a, 0x20, 0x57);                 /* accel 50 Hz, XYZ */
            si2c_write_reg(a, 0x21, 0x08);                 /* +-4 g */
            si2c_write_reg(a, 0x24, 0x70);                 /* compass hi-res 50 Hz */
            si2c_write_reg(a, 0x25, 0x20);                 /* +-4 gauss */
            si2c_write_reg(a, 0x26, 0x00);                 /* continuous */
            return true;
        }
    }
    if (si2c_probe(0x19)) {                                /* LSM303DLHC */
        g_chip = CHIP_LSM303DLHC; g_addr = 0x19;
        si2c_write_reg(0x19, 0x20, 0x57);                  /* 100 Hz, XYZ */
        si2c_write_reg(0x19, 0x23, 0x18);                  /* +-4 g, high resolution */
        si2c_write_reg(0x1E, 0x00, 0x14);                  /* compass 30 Hz */
        si2c_write_reg(0x1E, 0x01, 0x20);                  /* +-1.3 gauss */
        si2c_write_reg(0x1E, 0x02, 0x00);                  /* continuous */
        return true;
    }
    for (uint8_t a = 0x68; a <= 0x69; a++) {               /* MPU6050 */
        if (si2c_probe(a)) {
            g_chip = CHIP_MPU6050; g_addr = a;
            si2c_write_reg(a, 0x6B, 0x00);
            si2c_write_reg(a, 0x1A, 0x03);
            si2c_write_reg(a, 0x1C, 0x08);                 /* +-4 g */
            return true;
        }
    }
    g_chip = CHIP_NONE;
    return false;
}

/* accel in g, mag in gauss (mag may be all zero for MPU6050) */
static bool read_sensors(float a[3], float m[3]) {
    uint8_t b[6];
    memset(m, 0, 3 * sizeof(float));
    if (g_chip == CHIP_LSM303DLHC) {
        if (!si2c_read_regs(0x19, 0x28 | 0x80, b, 6)) return false;
        for (int i = 0; i < 3; i++) {
            int16_t v = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
            a[i] = (float)(v >> 4) * 0.002f;               /* 12-bit, 2 mg/LSB */
        }
        if (si2c_read_regs(0x1E, 0x03, b, 6)) {            /* X, Z, Y big-endian */
            int16_t x = (int16_t)((b[0] << 8) | b[1]);
            int16_t z = (int16_t)((b[2] << 8) | b[3]);
            int16_t y = (int16_t)((b[4] << 8) | b[5]);
            m[0] = x / 1100.0f; m[1] = y / 1100.0f; m[2] = z / 980.0f;
        }
    } else if (g_chip == CHIP_LSM303D) {
        if (!si2c_read_regs(g_addr, 0x28 | 0x80, b, 6)) return false;
        for (int i = 0; i < 3; i++)
            a[i] = (float)(int16_t)(b[2 * i] | (b[2 * i + 1] << 8)) * 0.000122f;
        if (si2c_read_regs(g_addr, 0x08 | 0x80, b, 6))
            for (int i = 0; i < 3; i++)
                m[i] = (float)(int16_t)(b[2 * i] | (b[2 * i + 1] << 8)) * 0.000160f;
    } else if (g_chip == CHIP_MPU6050) {
        if (!si2c_read_regs(g_addr, 0x3B, b, 6)) return false;
        for (int i = 0; i < 3; i++)
            a[i] = (float)(int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / 8192.0f;
    } else {
        return false;
    }
    for (int i = 0; i < 3; i++) a[i] *= IMU_ACCEL_SCALE;   /* module gain error */
    return true;
}

/* Pitch from gravity. The accelerometer also feels the car's own forward
 * acceleration (speeding up reads like nose-up), so that part, measured by the
 * wheel encoders, is subtracted first: lin_accel_g. */
static float accel_pitch(const float a[3], float lin_accel_g) {
    float fwd = a[IMU_FORWARD_AXIS] * (float)IMU_FORWARD_SIGN - lin_accel_g;
    float up = a[IMU_UP_AXIS] * (float)IMU_UP_SIGN;
    return atan2f(fwd, up) * RAD2DEG;
}

static float heading(const float m[3]) {
    int side = 3 - IMU_FORWARD_AXIS - IMU_UP_AXIS;         /* the remaining axis */
    return atan2f(m[side], m[IMU_FORWARD_AXIS] * (float)IMU_FORWARD_SIGN) * RAD2DEG;
}

/* ---------------------------------------------------------------- task */
static void post(event_type_t type, uint32_t payload) {
    controller_event_t e = { .raw = 0 };
    e.f.type = type;
    e.f.payload = payload & 0x0FFFFFFFu;
    controller_post_event(e);
}

static void imu_task(void *arg) {
    (void)arg;
    hump_detector_t hump;
    hump_init(&hump, HUMP_START_DEG, HUMP_END_DEG, HUMP_SETTLE_MM);
    float pitch = 0.0f, offset = 0.0f, yaw_rate = 0.0f, last_heading = 0.0f;
    float last_speed = 0.0f, lin_accel = 0.0f;           /* mm/s, mm/s^2 from encoders */
    bool have_heading = false;
    uint8_t failures = 0;
    TickType_t last_wake = xTaskGetTickCount();
    g_zero_requested = true;

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
        imu_status_t s = { .raw = 0 };
        float a[3], m[3];
        if (g_chip == CHIP_NONE || !read_sensors(a, m)) {
            if (++failures >= 25) {                        /* ~0.5 s: try to find it again */
                failures = 0;
                detect();
            }
            faults_set(FAULT_IMU);
            packed_publish(&g_status, s.raw);              /* available = 0 */
            continue;
        }
        failures = 0;
        faults_clear(FAULT_IMU);

        /* the car's own forward acceleration, from the wheel encoders */
        motion_status_t ms = motion_get_status();
        float speed = 0.5f * (float)(ms.f.left_mm_s + ms.f.right_mm_s);
        float accel_mm_s2 = (speed - last_speed) * 1000.0f / (float)IMU_PERIOD_MS;
        last_speed = speed;
        lin_accel += 0.3f * (accel_mm_s2 - lin_accel);     /* smooth the derivative */

        float raw_pitch = accel_pitch(a, lin_accel / 9810.0f);
        if (g_zero_requested) {                            /* average 25 samples */
            float sum = 0.0f;
            int n = 0;
            for (int i = 0; i < 25; i++) {                 /* car is still: no correction */
                if (read_sensors(a, m)) { sum += accel_pitch(a, 0.0f); n++; }
                vTaskDelay(pdMS_TO_TICKS(IMU_PERIOD_MS));
            }
            offset = n ? sum / (float)n : raw_pitch;
            pitch = 0.0f;
            g_zero_requested = false;
            last_wake = xTaskGetTickCount();
            continue;
        }
        pitch += IMU_PITCH_FILTER * ((raw_pitch - offset) - pitch);

        if (m[0] != 0.0f || m[1] != 0.0f || m[2] != 0.0f) {
            float h = heading(m);
            if (have_heading) {
                float d = fmodf(h - last_heading + 540.0f, 360.0f) - 180.0f;
                yaw_rate += 0.2f * (d * 1000.0f / IMU_PERIOD_MS - yaw_rate);
            }
            last_heading = h;
            have_heading = true;
        }
        float g = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        if (g >= COLLISION_G) {
            post(EVT_COLLISION, (uint32_t)clamp_i32((int32_t)(g * 16.0f), 0, 127));
        }
        hump_result_t h = hump_update(&hump, pitch, motion_distance_mm());
        if (h.f.valid && h.f.peak_mm >= HUMP_MIN_PEAK_MM &&
            h.f.length_4mm * 4u >= HUMP_MIN_LENGTH_MM) {
            post(EVT_HUMP, h.raw);              /* a real hump, not an acceleration blip */
        }

        s.f.pitch_half_deg = clamp_i32((int32_t)lroundf(pitch * 2.0f), -128, 127);
        s.f.yaw_rate_dps = clamp_i32((int32_t)lroundf(yaw_rate), -512, 511);
        s.f.accel_16th_g = (uint32_t)clamp_i32((int32_t)lroundf(g * 16.0f), 0, 127);
        s.f.available = 1;
        s.f.on_ramp = fabsf(pitch) >= HUMP_START_DEG;
        packed_publish(&g_status, s.raw);
    }
}

void imu_init(void) {
    si2c_init(IMU_SDA_GP, IMU_SCL_GP, IMU_I2C_KHZ);
    detect();
}

void imu_start_task(void) {
    BaseType_t ok = xTaskCreate(imu_task, "imu", 1024, NULL, PRIO_IMU, NULL);
    configASSERT(ok == pdPASS);
}

imu_status_t imu_get_status(void) {
    imu_status_t s;
    s.raw = packed_read(&g_status);
    return s;
}

void imu_request_zero(void) {
    g_zero_requested = true;
}
