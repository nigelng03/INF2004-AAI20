/** @file config.h
 *
 * @brief Every pin and tunable, ported from the tuned MicroPython prototype.
 *
 * Values marked MEASURED were found on the team's car (see docs/hardware.md
 * and docs/tuning_history.md). A different car must re-check them.
 * Unsigned constants carry a 'u' suffix and single-precision constants an 'f'
 * suffix (BARR-C rules 5.3c and 5.4b).
 */

#ifndef CONFIG_H
#define CONFIG_H

/* ------------------------------------------------------------------ UI */
#define NEOPIXEL_GP             18u
#define BUZZER_GP               22u
#define BTN_GO_GP               20u     /* Tap = drive, hold = motor test. */
#define BTN_CAL_GP              21u     /* Tap = line cal, hold = motion.  */
#define LONG_PRESS_MS           2000u
#define CONTROL_PERIOD_MS       10u

/* ---------------------------------------------------- Buddy 2: motion */
#define LEFT_MOTOR_A_GP         8u      /* Motor 1. */
#define LEFT_MOTOR_B_GP         9u
#define RIGHT_MOTOR_A_GP        10u     /* Motor 2. */
#define RIGHT_MOTOR_B_GP        11u
#define LEFT_MOTOR_REVERSED     0       /* MEASURED: both wheels forward. */
#define RIGHT_MOTOR_REVERSED    0
#define MOTOR_PWM_FREQ_HZ       2000u

#define LEFT_ENC_A_GP           16u     /* Grove 4. */
#define LEFT_ENC_B_GP           17u
#define RIGHT_ENC_A_GP          4u      /* Grove 3. */
#define RIGHT_ENC_B_GP          5u
#define LEFT_ENCODER_REVERSED   1       /* MEASURED: -3549 going forward. */
#define RIGHT_ENCODER_REVERSED  0

/* Used until a motion self-calibration is stored in flash. The mm per count
 * is the value the wall-approach calibration MEASURED on this car (it was
 * lost from flash when the calibration record changed on 2026-11-04).
 */
#define DEFAULT_MM_PER_COUNT    0.3177f
#define DEFAULT_TRACK_WIDTH_MM  120.0f
#define MAX_COUNTS_PER_S        2364.0f /* MEASURED: left 2364, right 2437. */

#define SPEED_PERIOD_MS         20u
#define SPEED_KP                0.0006f /* Duty per (count/s) of error.  */
#define SPEED_KI                0.003f  /* Duty per count of error.      */
#define SPEED_I_LIMIT           0.5f    /* Max duty from the integral.   */
#define SETTLE_SPEED_MM_S       15      /* After a move: wait until both */
#define SETTLE_MAX_MS           400u    /* wheels are below this speed.  */
#define TURN_SCALE_LEFT         1.0f    /* MEASURED on the mat (live.py    */
#define TURN_SCALE_RIGHT        1.2f    /* keys l/r/u): asked 90 / real.   */
                                        /* 17 Nov: left and U-turn OK,     */
                                        /* right only ~75 deg -> 90/75.    */
#define TURN_USE_COMPASS        1       /* Turns steer by the compass.     */
#define TURN_COMPASS_LEAD_DEG   4.0f    /* Stop this early (coasting).     */
/* Compass hard-iron correction (the car's own magnets), MEASURED 2026-11-24
 * from one slow full turn by hand on the mat (ellipse fit, all directions
 * covered, fit radius 0.87-1.10). The 17 Nov values (118, -190, 542, 534)
 * no longer matched: a left turn test read 91 deg but was really ~137.
 * Redo at the place you test, and if the IMU, motors or cables move.
 */
#define MAG_CENTRE_X_MG         149
#define MAG_CENTRE_Y_MG         (-97)
#define MAG_RADIUS_X_MG         365
#define MAG_RADIUS_Y_MG         373
#define TURN_TOLERANCE_DEG      3.0f    /* After a turn: correct if off  */
#define TURN_FIX_SPEED_MM_S     35.0f   /* by more, slowly, at most      */
#define TURN_FIX_TRIES          3u      /* this many times.              */
#define TURN_FIX_TIMEOUT_MS     2000u
#define STALL_MS                600u

/* ------------------------------------------------------ Buddy 3: line */
/* Viewed from behind: LEFT = L-bracket, MIDDLE = Grove 6, RIGHT = edge.
 * Cables since 2026-11-04: the L-bracket (barcode) sensor is on Grove 5 and
 * the right line sensor on Grove 7. Through Grove 5 the barcode sensor
 * reads thin bars clearly (white 434, thin 1139, thick 2441); through
 * Grove 7 it saturated (white 184, thin 260). Same sensor, same height.
 */
#define LINE_EDGE_GP            28u     /* Grove 7 A0, right of the middle. */
#define LINE_CENTER_GP          27u     /* Grove 6 A0 (D0 stays unplugged). */
#define LINE_OUTER_GP           26u     /* Grove 5 A0 (barcode sensor).     */
#define LINE_EDGE_ON_RIGHT      1
#define LINE_BLACK_IS_HIGH      1
#define LINE_CALIB_MS           6000u

#define STRADDLE_GAIN           1.0f
#define STRADDLE_BLIND_MS       700u
#define LINE_SEEN               0.45f
#define LINE_GLIMPSE            0.2f
#define OFF_TRACK_LEVEL         0.9f
#define OFF_TRACK_MS            600u
/* Pick-up stop (end of demo): every IR sensor dark (no surface) for
 * PICKUP_DARK_MS while level or tilted beyond PICKUP_TILT_DEG, or for
 * PICKUP_MAX_DARK_MS whatever the tilt (see vehicle_controller/pickup.h).
 */
#define PICKUP_DARK_MS          400u
#define PICKUP_MAX_DARK_MS      1200u
#define PICKUP_TILT_DEG         12.0f   /* Ramp: ~5 deg roll, ~4 pitch.    */

#define TUNED_AT_MM_PER_COUNT   0.5f    /* Line speeds below were tuned here. */
#define FOLLOW_SPEED_MM_S       150.0f
#define STEER_KP                60.0f   /* MEASURED: 80 was still jittery. */
#define STEER_KP2               0.0f    /* Extra gain x |error| in corners.
                                         * TRIED 60 with CORNER_SLOWDOWN 0.5
                                         * (2026-10-29): jittery turns, lost
                                         * the line, so back to 0.          */
#define STEER_KD                0.0f
#define STEER_FILTER            0.3f
#define STEER_MAX_FRAC          0.8f
#define CORNER_SLOWDOWN         0.0f    /* Base x (1 - this x |error|).
                                         * TRIED 0.5: worse.                */
#define SHARP_CORNER_START      0.6f    /* |error| above this = a sharp     */
#define SHARP_CORNER_MIN        0.5f    /* curve: slow down to this x base  */
                                        /* at full error (steering stays   */
                                        /* the same, so it turns tighter). */
                                        /* 10 Nov: error stuck at -14/15   */
                                        /* in the circle, line slid out.   */
#define RAMP_SPEED_FACTOR       0.7f    /* Slower while the car is tilted.  */
#define SEARCH_MAX_DEG          70.0f   /* Line search sweeps this far each
                                         * side, then stops (an unbounded
                                         * spin found the line backwards).  */
#define SEARCH_SPEED_MM_S       100.0f
#define LOST_TIMEOUT_MS         1500u

#define JUNCTION_CONFIRM_MM     5.0f    /* Was 12: a + crossing met ~20 deg */
                                        /* off is black on both sensors    */
                                        /* for only ~9 mm (missed, 17 Nov). */
#define JUNCTION_CLEAR_MM       30.0f
#define CROSSING_MAX_MM         150.0f
#define SENSOR_TO_AXLE_MM       140.0f  /* MEASURE (rough). */

/* Barcodes are read from the barcode sensor's analog output (A0); its D0
 * output and the trimmer are not used. See barcode.h and barcode_scan.h.
 */
#define BARCODE_SAMPLE_MS       2u
#define BARCODE_TRIGGER         700u    /* ADC counts above white = dark.  */
                                        /* 400 (tried 10 Nov) let the foam */
                                        /* track trigger and hold captures */
                                        /* open; track bars read 2600+.    */
#define BARCODE_END_COUNTS      160u    /* ~50 mm past the last dark spot. */
                                        /* Was 80 (25 mm): on small prints */
                                        /* the thin bars read faint, and   */
                                        /* *S* has ~32 mm (*A* ~44 mm) with*/
                                        /* only thin bars: the capture was */
                                        /* cut in two (17 Nov).            */
#define BARCODE_QUIET_MS        3000u   /* Or this long without dark (a  */
                                        /* slow hand push takes 1.5 s+   */
                                        /* over the thin-bar stretches). */
#define BARCODE_MAX_MS          8000u   /* A capture never lasts longer.  */
#define BARCODE_MIN_PEAKS       4u      /* Fewer dark peaks = a line, not  */
                                        /* a barcode: not reported.        */
#define BARCODE_SPEED_MM_S      80.0f   /* Was 120: wobbled. 50 (17 Nov): */
                                        /* no sharper (blur is the spot).  */
#define BARCODE_STEER_FACTOR    0.5f    /* Steering x this while reading;  */
                                        /* a lost line is then crossed    */
                                        /* straight, not searched for (a  */
                                        /* search spin swept the sensor   */
                                        /* across the bars, 10 Nov).      */
#define BARCODE_SENSOR_LEFT_MM  0.0f    /* MEASURE: the barcode sensor's   */
                                        /* sideways distance LEFT of the   */
                                        /* car's middle (between the two   */
                                        /* tyres). When the car turns, the */
                                        /* sensor moves less (or more) than*/
                                        /* the middle: the capture position*/
                                        /* is corrected with this. 0 = off.*/
#define BARCODE_TEST_MM         350.0f  /* Console 't': drive straight this */
#define BARCODE_TEST_SPEED_MM_S 100.0f  /* far (no line needed) and stop.   */

/* Barcodes are "*letter*", letter A-Z; every letter is read and reported,
 * and acts only if it is in the list. These four are the list at power-on
 * (the write-up's example: A left, B right, C straight, D U-turn); the
 * examiner's list (any letters, e.g. M L, Q L, X R) is set from the
 * dashboard (tools/live.py key k), no reflash.
 * The track sheets photographed on 2026-11-03 are 'A' and 'Y'.
 */
#define BARCODE_LETTER_LEFT     'A'
#define BARCODE_LETTER_RIGHT    'B'
#define BARCODE_LETTER_STRAIGHT 'C'
#define BARCODE_LETTER_UTURN    'D'

/* ------------------------------------------------------- Buddy 4: IMU */
/* LSM303DLHC on Grove 1. Its cable has SDA/SCL crossed, so software
 * (bit-bang) I2C is used: SDA GP1, SCL GP0. Swap the two jumpers to use
 * hardware I2C0.
 */
#define IMU_SDA_GP              1u
#define IMU_SCL_GP              0u
#define IMU_I2C_KHZ             100u
#define IMU_FORWARD_AXIS        1u      /* 0 = x, 1 = y, 2 = z. MEASURED: -y */
#define IMU_FORWARD_SIGN        (-1.0f)
#define IMU_UP_AXIS             2u      /* MEASURED: +z. */
#define IMU_UP_SIGN             1.0f
#define IMU_ACCEL_SCALE         0.826f  /* MEASURED: over-reads by 21 %. */
#define IMU_PITCH_FILTER        0.2f
#define IMU_PERIOD_MS           20u
#define HUMP_START_DEG          4.0f
#define HUMP_END_DEG            2.0f
#define HUMP_SETTLE_MM          60.0f
#define HUMP_MIN_PEAK_MM        8u      /* Smaller ones are vibration.     */
#define HUMP_MIN_LENGTH_MM      60u     /* (The IMU tilt is accel-only.)   */
/* Side ramp under ONE wheel: the car rolls, lift = track x tan|roll|
 * (2 rear wheels + front ball: exact whatever the ball distance). The
 * thresholds are first guesses: TUNE from an imu capture over the ramp.
 */
#define HUMP_TRACK_MM           0.0f    /* MEASURE: tyre centre to tyre    */
                                        /* centre. 0 = the motion track.   */
#define HUMP_LIFT_START_MM      3.0f    /* Lift that starts an event.      */
#define HUMP_LIFT_END_MM        1.5f    /* Below this the car is level.    */
#define HUMP_LIFT_SETTLE_MS     300u    /* Level this long ends an event.  */
#define HUMP_LIFT_MIN_MS        200u    /* Shorter events are jolts.       */
#define HUMP_LIFT_MIN_PEAK_MM   3.0f
#define HUMP_LIFT_MIN_LENGTH_MM 20u     /* Wheels must roll this far: no   */
                                        /* events when the car is picked   */
                                        /* up or tilted by hand (10 Nov:   */
                                        /* ~25 false beeps while idle).    */
#define HUMP_LIFT_END_FRACTION  0.4f    /* Or below 40 % of the peak.      */
#define HUMP_MAX_YAW_DPS        60.0f   /* No new event while spinning.    */
/* From 3 hand-push recordings (2026-11-04, ramp ~9 mm): pushes rocked the
 * roll by up to 6 deg; a 0.3 s average plus "steady" (mean change between
 * samples < 0.5 deg over 0.2 s) removed every false ramp and kept the
 * real one (9.2-9.7 mm in all three).
 */
#define HUMP_LIFT_AVG_SAMPLES   15u     /* 15 x 20 ms = 0.3 s average.     */
#define HUMP_SHAKE_SAMPLES      10u     /* Steadiness over 0.2 s.          */
#define HUMP_STEADY_DEG         0.5f    /* TUNE from a recording driving.  */
#define COLLISION_G             2.5f

/* ------------------------------------------------- Buddy 5: obstacles */
#define TRIG_GP                 3u      /* Grove 2. */
#define ECHO_GP                 2u
#define SERVO_GP                12u
#define SERVO_MIN_US            500
#define SERVO_MAX_US            2500
#define SERVO_REVERSED          0
#define SERVO_STEP_DEG          2       /* Calm: big jumps knocked it off. */
#define SERVO_STEP_MS           30u
#define SERVO_LIMIT_DEG         45
#define SERVO_SETTLE_MS         250u
#define PING_PERIOD_MS          60u
#define OBSTACLE_TRIGGER_CM     20u
#define OBSTACLE_CONFIRM        3u
#define OBSTACLE_MIN_CM         10u     /* Closer = the car seeing itself. */
#define OBSTACLE_RESUME_MARGIN_CM 5u
#define SCAN_START_DEG          (-45)
#define SCAN_STOP_DEG           45
#define SCAN_STEP_DEG           15
#define SCAN_FINE_STEP_DEG      5
#define SCAN_FINE_SPLIT_CM      3       /* Fill in where neighbours differ */
                                        /* by more (or echo / no echo).    */
#define SCAN_RANGE_CM           100u
#define OBSTACLE_DEPTH_TOL_CM   15u
#define OBSTACLE_JUMP_CM        5u      /* Bottle 28 cm / box 35 cm beside */
                                        /* it were merged at 8.            */
#define OBSTACLE_PATH_DEG       15      /* The obstacle is within +-this.  */
#define OBSTACLE_BEAM_HALF_DEG  15      /* Was 0 (MEASURED: a flat box read */
                                        /* its width). 10 Nov: a 10 cm     */
                                        /* obstacle read 32 cm wide.       */
#define OBSTACLE_ZONE_CM        30u     /* Beside it up to this far beyond */
                                        /* counts against the clearance.   */
#define OBSTACLE_NEED_CM        26u     /* Margin 10 + car width 16.       */
#define BYPASS_MARGIN_MM        90.0f   /* Clearance (100,40,80,50 tried). */
#define US_TO_AXLE_MM           70.0f   /* ESTIMATE: ultrasonic sensor to  */
                                        /* the rear (drive) axle.          */
#define CAR_REAR_OVERHANG_MM    50.0f   /* ESTIMATE: body behind the axle. */
                                        /* 17 Nov: the car turned to the   */
                                        /* line with its back still beside */
                                        /* the obstacle and hit it.        */
#define CAR_HALF_WIDTH_MM       80.0f
#define OBSTACLE_DEPTH_MM       120.0f  /* Track obstacle 10 cm + 2.     */
#define BYPASS_SPEED_MM_S       120.0f
#define BYPASS_TURN_SPEED_MM_S  60.0f   /* Turns: at 120 they slid past   */
                                        /* 90 deg on the foam (10 Nov).   */
#define BYPASS_ANGLE_DEG        90.0f   /* Turn out/back (45 = diagonal).  */
#define BYPASS_TOO_CLOSE_CM     12u     /* Detour legs: stop if anything   */
                                        /* is this close ahead (no crash). */
#define BYPASS_ALIGN_MIN_DEG    45.0f   /* Last turn onto the line: stop   */
#define BYPASS_ALIGN_MAX_DEG    120.0f  /* when it is seen in this range.  */
#define REACQUIRE_MAX_MM        500.0f
#define AVOID_ENABLED           1       /* Only once motion is calibrated. */

/* ------------------------------------------------ Buddy 1: telemetry */
#define DEVICE_ID               "robocar-01"
#define TOPIC_BASE              "robocar/" DEVICE_ID
#define TELEMETRY_PERIOD_MS     500u
#define HEARTBEAT_PERIOD_MS     2000u
#define LIVE_PERIOD_MS          50u     /* tools/live.py frame, 20 Hz. */
#define RECONNECT_PERIOD_MS     5000u

/* -------------------------------------------------- task priorities */
/* Higher number = higher priority. Motion is the tightest control loop. */
#define PRIO_MOTION             (tskIDLE_PRIORITY + 5u)
#define PRIO_LINE               (tskIDLE_PRIORITY + 4u)
#define PRIO_CONTROLLER         (tskIDLE_PRIORITY + 4u)
#define PRIO_SCANNER            (tskIDLE_PRIORITY + 3u)
#define PRIO_IMU                (tskIDLE_PRIORITY + 3u)
#define PRIO_BARCODE            (tskIDLE_PRIORITY + 2u)
#define PRIO_TELEMETRY          (tskIDLE_PRIORITY + 1u)
#define PRIO_CONSOLE            (tskIDLE_PRIORITY + 1u)

#endif /* CONFIG_H */

/*** end of file ***/
