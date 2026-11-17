# Tuning history and lessons (read before changing behaviour)

What was measured or tried on the real car, so nobody repeats a failed experiment.

## Line following (`config/config.h`)
| Date | Change | Result |
|---|---|---|
| 10-27 | 3 sensors for steering | Wrong per the brief (the outer sensor reads barcodes). Changed to 2 sensors. |
| 10-27 | "edge" mode (one sensor rides the line edge) | Doesn't fit our ~24 mm spacing on an 18 mm line |
| 10-27 | "straddle" mode, STEER_KP 100 + STEER_KD 600 | **Violent shaking**: derivative kick when the line jumps sensors |
| 10-27 | KD 0, KP 80, clamp correction to 80 % of base | Better, still jittery |
| 10-27 | "center_edge" mode | More jittery than straddle; reverted |
| 10-27 | **straddle, KP 60, STEER_FILTER 0.3** | **Good: "follows decently", runs the full figure-8 track** (current) |
| 10-29 | + STEER_KP2 60 (extra corner gain) + CORNER_SLOWDOWN 0.5 | **Worse**: jittery turns, lost the line, U-turns. Reverted to 0 |
| 10-29 | RAMP_SPEED_FACTOR 0.7 (slower while tilted) | Kept |
| 11-10 | SHARP_CORNER_START 0.6 / SHARP_CORNER_MIN 0.5: slow down only when \|error\| > 0.6 (down to half speed at full error), steering unchanged | To test: in the circle the error sat at -14/15 with full steering and the line slid out (live log 16:21) |
| 11-17 | (same) | Car held the circle on the track; kept |
| 11-17 | Turns: wait for wheels to stop after every move, compass-steered turns | Turns now ~90 deg on the foam (were 45-120) |
| 11-17 | JUNCTION_CONFIRM_MM 12 -> 5 | To test: + crossing after A was missed |

Known open issue: in tight corners the line sometimes slips outside both sensors (LEDs
cyan); the bounded search (+-70 deg) usually recovers. Change ONE value at a time.

## Off-track / crossings
- When the sensors leave the foam mat they read "black" (nothing reflects), which first
  looked like an endless crossing, so the car drove straight off. Fix: all sensors dark
  for 0.6 s = off track -> stop (suppressed while the IMU says the car is tilted).
- Crossings: both line sensors black = crossing; hold straight until both clear 30 mm.
- An open-ended spin to find a lost line made the car U-turn. Now a bounded sweep.

## IMU / humps
- False humps ("random double beeps"): the accelerometer reads speeding up as nose-up
  (0.1 g ~ 6 deg). Fixes: subtract the encoder-measured forward acceleration, and a hump
  must climb AND descend. A size threshold alone (8 mm / 60 mm) did not fix it.
- Module over-reads by 21 % -> IMU_ACCEL_SCALE 0.826.

## Obstacles
- The ultrasonic sees the car's own bracket/cables at 7-9 cm -> ignore < 10 cm while driving.
- "ECHO still high" from the previous ping must count as no new data, not as "clear".
- Fast servo moves knocked the sensor off -> 2 deg / 30 ms, +-45 deg.
- Bypass needs motion self-calibration (TRACK_WIDTH). The spin step has failed once
  (probably not enough straight line behind the car); distance = 0.3177 mm/count passed.

## Firmware gotchas
- RP2040 + FreeRTOS: `flash_safe_execute` refuses to write unless
  `PICO_FLASH_ASSUME_CORE1_SAFE=1` (set in CMakeLists.txt). Calibrations weren't saved before.
- Don't call FreeRTOS from an ISR before the scheduler starts (the barcode IRQ is enabled
  inside its task).
- The Pico SDK allows one GPIO IRQ callback: register through `drivers/board/gpio_irq.c`.
- Building pioasm with MSYS2 gcc fails on Windows: `tools/build.sh` uses the extension's prebuilt pioasm.
