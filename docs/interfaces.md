# Interfaces

All application data uses the **minimum number of bits** for its valid range
(change requirement "Minimum-Bit Data Representation"). Definitions live in
`rtos/packed.h`; each record is checked with `_Static_assert`.

## Packed records shared between tasks (one 32-bit word each)
| Record | Writer | Bits used | Fields (bits) |
|---|---|---|---|
| `packed_motion_cmd_t` | controller -> motion queue (length 1, overwrite) | 24 | left 11, right 11 (mm/s or duty %), mode 2 |
| `packed_motion_status_t` | motion task | 25 | left_mm_s 11, right_mm_s 11, left_stall 1, right_stall 1, calibrated 1 |
| `packed_line_status_t` | line task | 32 | edge 4, center 4, outer 4 (blackness 0..15), error 5 (-15..15, + = line LEFT), lost 1, last_side 1, crossing 1, junction 1, off_track 1, calibrated 1, seq 8, dark 1 (every sensor dark now: no surface) |
| `packed_barcode_result_t` | barcode task (in EVT_BARCODE) | 24 | c0/c1/c2 6 each (Code 39 index 0..43), length 2, command 3, valid 1 |
| `packed_obstacle_status_t` | scanner task | 18 | distance_cm 9 (511 = none), blocked 1, seq 8 |
| `packed_obstacle_profile_t` | controller (scan), also MQTT event OBSTACLE | 28 | distance 7 (cm), width 7 (cm), left_edge 5, right_edge 5 (5-deg steps), side_left 1, valid 1, left_blocked 1, right_blocked 1 |
| `packed_hump_result_t` | imu task (in EVT_HUMP) | 24 | peak_mm 8, length (4 mm units) 8, max_tilt 6 (deg), valid 1, one_wheel 1 (side ramp, from the roll) |
| `packed_imu_status_t` | imu task | 27 | pitch 8 (0.5 deg), yaw_rate 10 (deg/s), accel 7 (1/16 g), available 1, on_ramp 1 (pitched, or one wheel lifted) |
| `packed_imu_tilt_t` | imu task | 29 | pitch 10 (0.1 deg), roll 10 (0.1 deg), one-wheel lift 9 (0.1 mm) |
| `packed_imu_heading_t` | imu task -> motion turns | 13 | heading 12 (0.1 deg, clockwise, hard-iron corrected), valid 1 |
| `packed_barcode_raw_t` | barcode task -> telemetry (raw capture) | 20 | value 12 (raw ADC), d_left 4, d_right 4 (wheel counts moved in 2 ms, -8..7) |
| `packed_controller_status_t` | controller task | 25 | state 3, stop_reason 3 (NONE, USER, LINE_LOST, PICKED_UP, STALL, COLLISION, BARCODE, BYPASS_FAILED), pending_nav 3, last_barcode 6, max_hump_mm 8 (highest this run), obstacle_pause 1, crossing_hold 1 |
| `packed_controller_event_t` | any task or ISR -> controller queue (16) | 32 | type 4, payload 28 |
| fault mask `packed_fault_mask_t` | any task / ISR | 8 | MOTOR_STALL, ENCODER, IMU, NO_ECHO, WIFI_LOST, MQTT_LOST, LINE_LOST, OFF_TRACK |

Signed fields (speeds, line error, pitch, yaw rate) are stored as two's
complement in **unsigned** bit-fields (BARR-C rule 5.3a forbids signed
bit-fields): write them with `packed_to_field()` and read them with
`packed_sign_extend()` (both in `rtos/packed.h`).

Enums sized to their count: vehicle state 3 bits (6 states), nav command 3 (6),
stop reason 3 (8), motion mode 2 (3), event type 4 (10: NONE, BARCODE, HUMP, COLLISION, REMOTE_CMD, JUNCTION, TEST_DRIVE, OBSTACLE, SCAN_TEST, SERVO_TEST).

## Sharing rules (why there are no race conditions)
1. **One writer per record**: it builds the value locally and publishes it with a
   single aligned 32-bit store (`packed_publish`); readers do one 32-bit load
   (`packed_read`). Both are single instructions on the Cortex-M0+.
2. **The fault mask has several writers**: every set/clear happens inside
   `platform_critical_enter/exit` (interrupts masked; single core), see `rtos/faults.c`.
3. **ISR -> task** only through FreeRTOS primitives:
   task notifications (echo width), `xQueueSendFromISR` (events). Exception: the
   encoder counts are written only by the encoder ISR and read with one 32-bit load.
4. **Two-float calibration** values are copied under a critical section.
5. **Shared hardware** (ADC, ultrasonic) is guarded by mutexes.

## ISR -> task element formats
- Echo width (16 bits): microseconds, clamped to 65 ms.

## MQTT (binary; packed with explicit shifts in `frame.c`, MSB first)
Topic base `robocar/robocar-01/`.
| Topic | Dir | Bytes | Content |
|---|---|---|---|
| `t` | car -> PC, every 500 ms + on state change | 14 | version 3, seq 8, state 3, stop_reason 3, pending_nav 3, faults 8, speed_left 11, speed_right 11, distance_cm 16, line_error 5, line_lost 1, crossing 1, off_track 1, obstacle_cm 9, pitch (0.5 deg) 8, barcode symbol 6 (63 = none), highest hump peak this run mm 8, 7 spare |
| `hb` | car -> PC, every 2 s | 4 | version 3, uptime_s 21, rssi 8 |
| `e` | car -> PC, QoS 1 | 4 | event type 4 + payload 28 (BARCODE: barcode result, HUMP: hump result, OBSTACLE: obstacle profile) |
| `f` | car -> PC, every 50 ms | 19 | live: version 3, seq 8, state 3, raw IR edge/center/outer 12 each, line_error 5, lost 1, crossing 1, barcode_busy 1, speed_left/right 11 each, distance_mm 16 (wraps), roll 10 (0.1 deg), lift 9 (0.1 mm), steady 1, obstacle_cm 9, mag_x 12, mag_y 12 (mG, compass), 3 spare |
| `bc` | car -> PC, after each capture | 6 + 1.5 per reading | header 48: version 3, capture 5, part 4, parts 4, count 11, symbol 6 (63 = not decoded), by_time 1, strong_peaks 6, 8 spare; then up to 128 readings x 12 bits |
| `br` | car -> PC, after `bc` | 4 + 2.5 per sample | header 32: version 3, capture 5, part 6, parts 6, total 12; then up to 64 samples x 20 bits (`packed_barcode_raw_t`) |
| `s` | car -> PC, retained | 1 | 1 = online, 0 = offline (last will) |
| `c` | PC -> car | 1 | command 3 + argument 5: 1 START, 2 STOP, 3 SPEED (arg x 16 mm/s), 4 NAV (arg = nav command) |
| `map` | PC -> car, retained | 26 | what each letter A..Z does, one ASCII byte each: `L` left, `R` right, `S` straight, `U` U-turn, `-` nothing; retained so the car gets it again after a restart (live.py key `k`) |
| `m` | car -> PC, retained | 26 | the list the car is using (same layout); sent on connect and after every `map` (an invalid `map` is ignored) |

Live dashboard (saves everything to `logs/`): `python tools/live.py [broker-ip]`.
Decode / send from a PC: `python tools/decode_frames.py live <broker-ip>`,
`python tools/decode_frames.py c NAV LEFT`.
