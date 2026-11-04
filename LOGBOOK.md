# Logbook

## 2026-11-04 — Side ramp read while driving

Test drive (GP20 + GP21, 100 mm/s, 1114 counts = 354 mm, no USB), right wheel over
the team's ramp, read back with `console.py imulog`: **11 mm** (10.7 mm before
rounding), one beep after the wheel came down, no false ramp. On the flat the motors
shake the lift reading to at most 1.6 mm (start is 3 mm); coming off the ramp and
stopping rocked it to 2.5 mm. The wheel was on the ramp from about 1.7 s to 3.1 s
(~140 mm). The roll stayed "steady" on the ramp, so the gate does not block a real
ramp while driving. Hand pushes read 9.2-9.7 mm for the same ramp; both use the
120 mm default track. The drive is a host test (124 checks). Still to do: measure the
real track width and the ramp height, then a run on the track (GP20).

## 2026-11-04 — Side ramp: first recordings (hand pushes)

Three `console.py imu` recordings, one wheel pushed slowly up the team's small ramp
(wheels not turning, so the car slides). Level roll +0.3 deg. In each one the first
~4 s rock the car by up to +-6 deg from sample to sample (the push), then the roll
moves smoothly to about -4 deg and stays there (the wheel on top). The three HUMP
reports (13, 7, 7 mm) all came from the rocking; the real ramp never ended inside
the 10 s. With the 120 mm default track the ramp reads 9.1-9.7 mm in all three.
Fix: the lift now uses the roll averaged over 0.3 s, and a ramp only starts (and its
peak only grows) while the roll is steady (mean change between samples < 0.5 deg
over 0.2 s). Replayed on the recordings: no false ramp, the real one 9.2-9.7 mm.
The tester confirmed imu_223746 was a full pass (push, slowly up, slowly down). It
ends about 1 deg off the starting level, so the lift never got below 1.5 mm and the
ramp was never reported. A ramp now also ends below 40 % of its own peak, and a new
one can only start after the lift has dropped below 3 mm again (no tail "second
ramp"). Replayed: 223746 gives exactly one ramp, 9.4 mm; the other two stay on top
(no report, 9.2 / 9.7 mm so far). Both recordings are host tests (122 checks). The
IMU capture is now up to 15 s (`console.py imu` = 3 s, `imu 8` = 8 s; the PC
sends `x` to stop it). The USB cable is too short for a test drive, so the IMU task
now records 6 s of tilt from the start of every test drive (GP20 + GP21), and
`console.py imulog` (console `j`) reads it back afterwards with the drive's highest
ramp; the test drive also resets the highest ramp. Still to do: a recording with the car driving itself over
the ramp, and the real track width.

## 2026-11-04 — Side ramp height (one wheel)

Team note: the ramp is beside the line, so only one wheel climbs it. The old hump
detector used the pitch only and would miss it. With this car's layout (2 rear wheels,
front ball) lifting one wheel by h rolls the car so that h = track x tan|roll|, exactly
(checked numerically: 3/5/10/20 mm give 3.0/5.0/10.0/20.1 mm; the ball distance
cancels out). The IMU task now also computes the roll (third accelerometer axis, zeroed
with the pitch), the lift every 20 ms, and a timed one-wheel event (start 3 mm, level
below 1.5 mm for 300 ms, at least 200 ms long, no new event while the compass yaw rate
is above 60 deg/s). It works when pushed by hand. EVT_HUMP carries a one_wheel bit; the
controller keeps the highest peak of the run (reset at GP20 start) and reports it in
the status and MQTT telemetry. New console `i` / `console.py imu` capture. 116 host
checks. Not yet tried on the car; the track width is still the 120 mm default.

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
