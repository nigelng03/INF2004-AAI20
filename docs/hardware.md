# Hardware

| Part | What it is | Code | Findings on our car |
|---|---|---|---|
| Controller | Raspberry Pi **Pico WH** (RP2040, CYW43439 WiFi) on a Cytron **ROBO PICO** | `rtos/main.c` | USB serial = a COM port with VID 0x2E8A. Nothing moves until GP20 is pressed. |
| Motors | 2x DC gear motors on the ROBO PICO driver | `subsystems/buddy2_motion_control/motion.c` | Well matched: ~2364 / 2437 encoder counts/s at full power. Motor check at 60 %: L +1337, R +1373 counts in 1 s. |
| Wheel encoders | Hall quadrature, 2 channels each | `motion.c` (ISR on channel A rising) | Left counts backwards (reversed in config). **0.3177 mm per count** (measured by the wall-approach self-calibration). |
| Line sensors | 3x **TCRT5000** IR modules (A0 analog + D0 comparator with trimmer) | `subsystems/buddy3_line_barcode/line*.c` | A0 is LOW over white/close (~200-1100 of 4095), HIGH over black or nothing. Only works 3-8 mm above the surface. The trimmer only affects D0. |
| Barcode sensor | The L-bracket TCRT5000 (left side, ~5 cm ahead of the others), on **Grove 5** | `barcode.c` (A0 every 2 ms, binned by encoder count), `barcode_scan.c` (decoder) | Sees a patch several mm wide: thick bars and wide spaces are clear, runs of thin bars blur into one grey level (recorded 2026-11-04), so the decoder works from the thick bars and wide spaces. The D0 output and trimmer are not used. It sits on the car's **left**; the team notes say the track's barcodes are on the **right** of the line: check on the track. |
| IMU | Board printed **GY-511**; on this car it's an **LSM303DLHC** (accel 0x19 + compass 0x1E). A second board tried was an LSM303D (0x1D/0x1E, ID 0x49) | `subsystems/buddy4_imu_terrain/imu.c`, `drivers/imu/soft_i2c.c` | **No gyroscope**: turn rate comes from the compass. Wire to 3.3V/GND/SCL/SDA (NOT VIN). Reads 21 % high: `IMU_ACCEL_SCALE 0.826`. Mounted flat: forward = chip -Y, up = chip +Z (so the third axis, X, gives the roll). (LSM303D only: SA0 must be tied to GND or 3.3V, or its address flips.) |
| Ultrasonic | HC-SR04 type on a servo | `subsystems/buddy5_obstacle_avoidance/scanner.c` | Holds ECHO high ~200 ms after a ping that hears nothing (handled). Sees the car's own bracket/cables at 7-9 cm, so echoes < 10 cm are ignored while driving. Fast servo moves knocked the sensor off: the servo now moves 2 deg / 30 ms, max +-45 deg. |
| WiFi | CYW43439 on the Pico W | `subsystems/buddy1_wifi_telemetry/telemetry.c` | **2.4 GHz WPA2-Personal only.** SIT-WIFI (WPA2-Enterprise) does not work: use a phone hotspot. |
| Storage | Last 4 KB flash sector | `drivers/board/storage.c` | Line + motion calibration survive power-off and reflashing. |

## Known quirks
- Unplugging USB can **restart** the car (power dip at the USB -> battery switchover).
  Harmless: calibrations reload from flash.
- The power switch must be ON before unplugging USB, or the car switches off.
- Grove 5 and Grove 6 both carry GP26: never connect a signal to GP26 on both.
