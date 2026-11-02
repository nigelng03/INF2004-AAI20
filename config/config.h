/*
 * config.h - every pin and tunable, ported from the tuned MicroPython prototype.
 * Values marked MEASURED were found on the team's car (see docs/hardware.md and
 * docs/tuning_history.md). A different car must re-check them.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------------------------------------------------------------- UI */
#define NEOPIXEL_GP             18
#define BUZZER_GP               22
#define BTN_GO_GP               20      /* short = drive, hold 2 s = motor check   */
#define BTN_CAL_GP              21      /* short = line calibration, hold = motion */
#define LONG_PRESS_MS           2000
#define CONTROL_PERIOD_MS       10

/* ---------------------------------------------------------------- Buddy 2: motion */
#define LEFT_MOTOR_A_GP         8       /* Motor 1 */
#define LEFT_MOTOR_B_GP         9
#define RIGHT_MOTOR_A_GP        10      /* Motor 2 */
#define RIGHT_MOTOR_B_GP        11
#define LEFT_MOTOR_REVERSED     0       /* MEASURED: both wheels forward */
#define RIGHT_MOTOR_REVERSED    0
#define MOTOR_PWM_FREQ_HZ       2000

#define LEFT_ENC_A_GP           16      /* Grove 4 */
#define LEFT_ENC_B_GP           17
#define RIGHT_ENC_A_GP          4       /* Grove 3 */
#define RIGHT_ENC_B_GP          5
#define LEFT_ENCODER_REVERSED   1       /* MEASURED: counted -3549 going forward */
#define RIGHT_ENCODER_REVERSED  0

/* Placeholders until motion self-calibration (stored in flash, see storage.c). */
#define DEFAULT_MM_PER_COUNT    0.5f
#define DEFAULT_TRACK_WIDTH_MM  120.0f
#define MAX_COUNTS_PER_S        2364.0f /* MEASURED: left 2364, right 2437 */

#define SPEED_PERIOD_MS         20
#define SPEED_KP                0.0006f /* duty per (count/s) error  */
#define SPEED_KI                0.003f  /* duty per count of error   */
#define SPEED_I_LIMIT           0.5f    /* max duty from the integral */
#define STALL_MS                600

/* ---------------------------------------------------------------- Buddy 3: line */
/* Viewed from behind: LEFT = L-bracket (Grove 7), MIDDLE = Grove 6, RIGHT = Grove 5. */
#define LINE_EDGE_GP            26      /* Grove 5 A0, right of the middle sensor */
#define LINE_CENTER_GP          27      /* Grove 6 A0 (its D0 must stay unplugged) */
#define LINE_OUTER_GP           28      /* Grove 7 A0 (barcode sensor) */
#define LINE_EDGE_ON_RIGHT      1
#define LINE_BLACK_IS_HIGH      1
#define LINE_CALIB_MS           6000

#define STRADDLE_GAIN           1.0f
#define STRADDLE_BLIND_MS       700u
#define LINE_SEEN               0.45f
#define LINE_GLIMPSE            0.2f
#define OFF_TRACK_LEVEL         0.9f
#define OFF_TRACK_MS            600u

#define TUNED_AT_MM_PER_COUNT   0.5f    /* line speeds below were tuned at this */
#define FOLLOW_SPEED_MM_S       150.0f
#define STEER_KP                60.0f   /* MEASURED: 80 was still jittery */
#define STEER_KP2               0.0f    /* extra gain x |error| in corners. TRIED 60 with
                                         * CORNER_SLOWDOWN 0.5 (2026-10-29): jittery turns,
                                         * lost the line -> back to 0 (the tuned behaviour) */
#define STEER_KD                0.0f
#define STEER_FILTER            0.3f
#define STEER_MAX_FRAC          0.8f
#define CORNER_SLOWDOWN         0.0f    /* base speed x (1 - this x |error|). TRIED 0.5: worse */
#define RAMP_SPEED_FACTOR       0.7f    /* slow down while the IMU says the car is tilted */
#define SEARCH_MAX_DEG          70.0f   /* line search: sweep this far to each side, then stop
                                         * (an unbounded spin found the line backwards = U-turn) */
#define SEARCH_SPEED_MM_S       100.0f
#define LOST_TIMEOUT_MS         1500u

#define JUNCTION_CONFIRM_MM     12.0f
#define JUNCTION_CLEAR_MM       30.0f
#define CROSSING_MAX_MM         150.0f
#define SENSOR_TO_AXLE_MM       140.0f  /* MEASURE (rough) */

#define BARCODE_GP              7       /* Grove 7 D0 */
#define BARCODE_BLACK_LEVEL     1
#define BARCODE_QUIET_MS        250u
#define BARCODE_MIN_ELEMENT_US  800u
#define BARCODE_MIN_RATIO_X10   15
#define BARCODE_SPEED_MM_S      120.0f

/* ---------------------------------------------------------------- Buddy 4: IMU */
/* LSM303DLHC on Grove 1. Its cable has SDA/SCL crossed, so software (bit-bang)
 * I2C is used: SDA GP1, SCL GP0. Swap the two jumpers to use hardware I2C0. */
#define IMU_SDA_GP              1
#define IMU_SCL_GP              0
#define IMU_I2C_KHZ             100
#define IMU_FORWARD_AXIS        1       /* 0 = x, 1 = y, 2 = z   MEASURED: -y */
#define IMU_FORWARD_SIGN        (-1)
#define IMU_UP_AXIS             2       /* MEASURED: +z */
#define IMU_UP_SIGN             1
#define IMU_ACCEL_SCALE         0.826f  /* MEASURED: module over-reads by 21% */
#define IMU_PITCH_FILTER        0.2f
#define IMU_PERIOD_MS           20
#define HUMP_START_DEG          4.0f
#define HUMP_END_DEG            2.0f
#define HUMP_SETTLE_MM          60.0f
#define HUMP_MIN_PEAK_MM        8       /* smaller "humps" are accelerations/vibration */
#define HUMP_MIN_LENGTH_MM      60      /* (the IMU tilt is accelerometer-only)        */
#define COLLISION_G             2.5f

/* ---------------------------------------------------------------- Buddy 5: obstacles */
#define TRIG_GP                 3       /* Grove 2 */
#define ECHO_GP                 2
#define SERVO_GP                12
#define SERVO_MIN_US            500
#define SERVO_MAX_US            2500
#define SERVO_REVERSED          0
#define SERVO_STEP_DEG          2       /* calm: the old jumps knocked the sensor off */
#define SERVO_STEP_MS           30
#define SERVO_LIMIT_DEG         45
#define SERVO_SETTLE_MS         250
#define PING_PERIOD_MS          60
#define OBSTACLE_TRIGGER_CM     20
#define OBSTACLE_CONFIRM        3
#define OBSTACLE_MIN_CM         10      /* closer = the car seeing itself */
#define OBSTACLE_RESUME_MARGIN_CM 5
#define SCAN_START_DEG          (-45)
#define SCAN_STOP_DEG           45
#define SCAN_STEP_DEG           15
#define SCAN_FINE_STEP_DEG      5
#define SCAN_RANGE_CM           100
#define OBSTACLE_DEPTH_TOL_CM   15
#define OBSTACLE_JUMP_CM        8
#define BYPASS_MARGIN_MM        100.0f
#define CAR_HALF_WIDTH_MM       80.0f
#define OBSTACLE_DEPTH_MM       200.0f
#define BYPASS_SPEED_MM_S       120.0f
#define REACQUIRE_MAX_MM        500.0f
#define AVOID_ENABLED           1       /* only once motion is self-calibrated */

/* ---------------------------------------------------------------- Buddy 1: telemetry */
#define DEVICE_ID               "robocar-01"
#define TOPIC_BASE              "robocar/" DEVICE_ID
#define TELEMETRY_PERIOD_MS     500
#define HEARTBEAT_PERIOD_MS     2000
#define RECONNECT_PERIOD_MS     5000

/* ---------------------------------------------------------------- task priorities */
/* Higher number = higher priority. Motion is the tightest control loop. */
#define PRIO_MOTION             (tskIDLE_PRIORITY + 5)
#define PRIO_LINE               (tskIDLE_PRIORITY + 4)
#define PRIO_CONTROLLER         (tskIDLE_PRIORITY + 4)
#define PRIO_SCANNER            (tskIDLE_PRIORITY + 3)
#define PRIO_IMU                (tskIDLE_PRIORITY + 3)
#define PRIO_BARCODE            (tskIDLE_PRIORITY + 2)
#define PRIO_TELEMETRY          (tskIDLE_PRIORITY + 1)

#endif /* CONFIG_H */
