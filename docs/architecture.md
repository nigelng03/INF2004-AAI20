# Architecture

C (Pico SDK 2.x) + **FreeRTOS V11** (kernel as a submodule in `lib/FreeRTOS-Kernel`),
**single core, SMP off** as in INF2004 Lab 5. The team README originally said
µT-Kernel; this branch uses FreeRTOS. See "Open decisions" in `CLAUDE.md`.

## Tasks and interrupts
| Task / ISR | Prio | Period | Folder | Publishes (bit-packed, see `interfaces.md`) |
|---|---|---|---|---|
| `motion` | 5 | 20 ms | `subsystems/buddy2_motion_control` | `packed_motion_status_t`; PID per wheel, stall detection |
| `line` | 4 | 10 ms | `subsystems/buddy3_line_barcode` | `packed_line_status_t`; `EVT_JUNCTION` |
| `control` | 4 | 10 ms | `vehicle_controller` | `packed_controller_status_t`; motion commands |
| `scanner` | 3 | 60 ms | `subsystems/buddy5_obstacle_avoidance` | `packed_obstacle_status_t` |
| `imu` | 3 | 20 ms | `subsystems/buddy4_imu_terrain` | `packed_imu_status_t`, `packed_imu_tilt_t`; `EVT_HUMP` (both wheels or one wheel), `EVT_COLLISION` |
| `barcode` | 2 | 2 ms | `subsystems/buddy3_line_barcode` | `EVT_BARCODE` (samples the barcode sensor's ADC, bins by encoder count, decodes) |
| `telemetry` | 1 | 50 ms | `subsystems/buddy1_wifi_telemetry` | MQTT binary frames |
| `console` | 1 | 50 ms | `rtos` | USB diagnostics (`s`, `r`, `w`, `b`, `d`, `c`); `t` posts `EVT_TEST_DRIVE` (or press GP20 + GP21 together) |
| encoder ISR | - | edges | `motion.c` | 32-bit wheel counts |
| echo ISR | - | edges | `scanner.c` | 16-bit pulse width -> task notification |

`drivers/board/gpio_irq.c` owns the single GPIO IRQ callback the SDK allows per core
and routes each pin to its driver.

## Data flow
```
 IR sensors --ADC--> line task --line_status--> \
 IR sensor --ADC--> barcode task --EVT--> \
 echo ISR --notify--> scanner task --obstacle_status--> > control task --motion_cmd--> motion task --PWM--> motors
 IMU (soft I2C) --> imu task --imu_status / EVT--> /                     ^ encoder ISR counts
 MQTT cmd --> telemetry task --EVT_REMOTE_CMD--> /
 every packed status ---------------------------------> telemetry task --binary frames--> MQTT broker
```

## Vehicle controller states (`vehicle_controller/controller.c`)
| State | LEDs | Meaning |
|---|---|---|
| IDLE | blink yellow (calibrated) / red (needs line calibration) | waiting for a button |
| CALIBRATING | blue | line (6 s slide) or motion self-calibration |
| FOLLOW | green; purple + beep = paused for an obstacle | line following, crossings, barcodes, junctions |
| LOST | cyan | bounded search sweep (+-70 deg) for the line |
| AVOID | purple | servo scan + bypass (only after motion self-calibration) |
| STOPPED | red | reason in telemetry (user, line lost, off track, stall, collision, barcode, bypass failed) |

Buttons: **GP21** = line calibration, **hold GP21 2 s** = motion self-calibration,
**GP20** = start, **hold GP20 2 s** = motor check, **any button while driving** = stop.
Hump or side ramp detected: double high beep while driving, one 300 ms beep (2000 Hz) when IDLE.

## Line following (tuned on the track)
"Straddle" mode: the 18 mm line runs **between** the middle and right IR sensors
(~24 mm apart). Error = blackness(right) - blackness(middle). Both sensors black =
crossing another line -> hold straight until past it. All sensors dark 0.6 s = off
the mat / lifted -> stop (ignored while the IMU says the car is tilted on a ramp).
