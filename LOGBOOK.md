# Logbook

## 2026-11-04 — First barcode read on the car

Barcode test drive (GP20 + GP21) over the short track sheet: the car read **`Y`** by
wheel distance (fit 0.05 narrow units, narrow bar measured 2.9 mm, thick bars at 44, 56,
98, 122, 139, 152 mm). Then the long sheet: **`A`** -> nav 1 (left), fit 0.01, narrow 4.4 mm (a larger print),
thick bars at 53, 70, 113, 165, 190, 207 mm. Both captures are host tests (103 checks).
The idle result beeps are now longer (300 ms high / 2 x 200 ms low): the 80 ms beep was
missed when it came just as the test drive stopped. No beep was heard even then, so the
result may have been dropped: the controller queue (16) can fill during a blocking test
drive. Queue now 32, and the barcode task waits up to 5 s for room instead of dropping.
On the track a `+` crossing follows the middle barcode by only a few cm, so a capture
now ends 25 mm (not 50 mm) after the last dark spot: the crossing line stays out of
the capture and the command is stored before the car reaches the crossing.

## 2026-11-04 — Barcode hand tests; test drive

Hand pushes do not turn the wheels (the gearboxes hold them; the car slides), so the
wheel counts stayed 0. Added a time-binned fallback for that case, a 3 s end-of-barcode
wait (a slow push spent >1.5 s on the thin-bar stretch and split the capture), and a
stricter fit limit (0.25: an uneven 12 s push had misread `Y` as `J` at 0.34). The
course's `Barcode_Sample.pdf` (`*A*`, `*Z*`, wide = 3.0 x narrow) matches the decoder;
host tests now include it (101 checks). Captures now keep 285 mm after the first dark
bar (a full-size print is ~300 mm). New barcode test drive (GP20 + GP21 together, or console `t`):
35 cm straight from IDLE, then stop, so the motors turn the wheels as on the track.

## 2026-11-04 — Barcodes read from the sensor's analog output, by distance

Hand tests showed the L-bracket sensor could not see thin bars through its D0 output.
Findings, all with the robot on the bench:
- The same sensor at the same height read white 184 / thin bar 260 on Grove 7, but white
  434 / thin 1139 / thick 2441 on Grove 5. So the cables were swapped: barcode sensor on
  Grove 5 (GP26), right line sensor on Grove 7 (GP28). The calibration record's magic
  changed ("RCB2"), so the line calibration must be redone once.
- 8-second recordings of both track sheets (new console command `c`) showed the sensor
  blurs: thick bars and wide spaces are clear, runs of thin bars become one grey level,
  and hand-pushing speed varied by about 50 % within one pass.
New decoder `barcode_scan.c`: the barcode task samples A0 every 2 ms and averages it into
one bin per wheel-encoder count (0.32 mm), so speed does not matter; the decoder finds the
6 thick bars, fits every letter A-Z (both directions, ratios 2.2-3.6), and picks the fit
whose wide spaces are the lightest. It rejects rather than guesses (fit error limit 0.35
narrow units). D0, the trimmer, the edge ISR and BARCODE_GP are no longer used.
Verified on the PC: all 52 letter/direction cases under 4 blur/ratio settings, a plain
track line (no read), the real `Y` recording (reads `Y`), the real `A` recording (rejected,
never misread: its timing is uneven, which encoder bins remove). 93 host checks, 0 BARR-C
findings, both firmware builds clean. Not yet tested on the car. New console: `b` (thick
bars + result), `d` / `console.py dump` (the capture's readings).

## 2026-11-03 — Barcode reading (Buddy 3): letter table, feedback, console view

The Code 39 capture (edge ISR) and decoder were already in place. Added: a letter ->
command table in `config/config.h` (A left, B right, C straight, D U-turn, from the
write-up's example; `Y` is reported but ignored until its meaning is known); the decoder
keeps the last capture (`barcode_get_last`); when the car is IDLE a read beeps once
(decoded) or twice low (not decoded) so the sensor can be tested by hand; console
command `b` prints the last capture's widths and result; `tools/console.py watch`
streams the car's output. Measured the two track sheets from photos: they decode to `Y`
and `A`, and both are now host tests (forward, reversed, rescaled). 86 host checks pass,
0 BARR-C findings, both firmware builds clean. Not yet tested on the car: the barcode
sensor still has to be moved/lowered (see CLAUDE.md open decisions).

## 2026-11-03 — BARR-C:2018 coding standard pass (all subsystems)

Rewrote every team C file (rtos, drivers, all five subsystems, vehicle controller,
host tests) to the Barr Group Embedded C Coding Standard 2018, keeping the behaviour
the same. Braces on their own lines, 80-column lines, Doxygen comments, module
prefixes on public names (`packed_*` types, `soft_i2c_*`, `motion_calc_*`,
`line_logic_calib_*`, `frame_bits_*`, `obstacle_profile_build`, `main_assert_failed`),
`g_`/`p_`/`b_`/`h_` variable prefixes, constant-first comparisons, commented casts,
`float32_t`, no signed bit-fields (`packed_to_field` / `packed_sign_extend`), no
`goto`/`continue`, single-exit functions, `/*** end of file ***/`. Added
`tools/barr_check.py` (runs at the end of `run_host_tests.sh`),
`docs/coding_standard.md` (rule table + deviations), `docs/abbreviations.md`,
`docs/templates/`, and LF line endings in `.gitattributes`. The MQTT byte format is
unchanged (a host test now compares the reference frame byte for byte).
Verified: firmware builds with `-Wall -Wextra` and no warnings (with and without
`wifi_secrets.h`), 82 host checks pass, 0 BARR-C findings. Not yet re-tested on the
car.

## 2026-11-03 — FreeRTOS firmware added (branch `feature/freertos-firmware`)

Added a complete firmware in the agreed structure: C + Pico SDK 2.3.1 + FreeRTOS V11.3.2
(submodule, single core). Seven tasks (motion, line, controller, scanner, IMU, barcode,
telemetry) plus a USB console, and three ISRs (encoders, barcode edges, ultrasonic echo).
All application data is bit-packed per the Minimum-Bit Data Representation change
requirement (`rtos/packed.h`), with one shared 8-bit fault mask and binary MQTT frames
(14-byte telemetry). Prototyped and tuned in MicroPython on the car from 2026-10-20 to 10-29,
then ported to C. Verified on the car: line following on the figure-8 track, obstacle
stop, IMU, flash-stored calibrations, WiFi/MQTT both ways. 78 host unit-test checks.
Filled in `docs/` (architecture, interfaces, pin layout, hardware, requirements, tuning
history) and added `CLAUDE.md` for setup. Open: µT-Kernel vs FreeRTOS, barcode sensor
placement, motion-calibration spin step, barcode letter meanings.

## 2026-09-29 — Repository structure refined per confirmed Buddy allocation

Refined the repository structure to reflect the confirmed modular Buddy allocation. Hardware drivers, subsystem logic, RTOS coordination, and vehicle-level control have been separated into distinct directories (`drivers/`, `subsystems/`, `rtos/`, `vehicle_controller/`) to support independent development by each Buddy and later integration. Expanded `drivers/` into per-component folders (motor, encoder, ir_sensor, imu, ultrasonic, servo, wifi), standardized the five `subsystems/buddyN_*` folders, mirrored the structure under `tests/`, and added placeholder documentation pages under `docs/`. No implementation code, pin assignments, RTOS task definitions, or build configuration were added — structure only.
