# Logbook

## 2026-11-24 - Compass recalibrated, examiner's barcode list from the dashboard

**Compass.** The left turn test turned visibly more than 90 deg although the
compass said 91. In the recording the corrected field was only 0.26-0.32 of the
calibrated size: the hard-iron values from 17 Nov did not fit where we tested.
Recalibrated from one slow full turn by hand on the mat (ellipse fit, all
directions covered, fit radius 0.87-1.10): centre (149, -97) mG, radius
365 x 373 (was 118, -190, 542, 534). With the new values the earlier left turn
works out at ~137 deg, which matches what we saw. **Recalibrate where you test
or demo** (spin the car once by hand with the dashboard running, then fit the
mag_x/mag_y columns of live.csv). Turn test with the new values: still to do.

**Barcode list from the dashboard.** The examiner chooses on the day which
letters do what (several letters, any of left / right / straight / U-turn).
live.py key `k`: type pairs, e.g. `M L, Q L, X R, B U`, Enter. The car keeps
one action per letter A-Z (`barcode_set_letters`), confirms the list it uses on
`.../m`, and the dashboard shows it ("LEFT M Q  RIGHT X ..."). The list is a
retained MQTT message, so the car gets it back after a restart (unplugging USB).
An invalid list is refused (the old one stays). Tested on the car: list sent and
confirmed in 0.2 s, invalid list refused, list back after a reboot in 7 s.
Default at power-on: A left, B right, C straight, D U-turn (config.h).

**Also.** Pulled Darius's pick-up stop (main, 21 Nov) and flashed it; after the
earlier firmware the car was on WiFi but never reached the broker, a reflash
fixed it.

185 host checks, 0 BARR-C findings, clean build.

## 2026-11-21 - Pick-up stop (end of demo)

Rubric: stop the motors when the car is picked up. The old check stopped with
`STOP_OFF_TRACK` when every IR sensor read dark (no surface) for 600 ms, but only
while the IMU did not say "on a ramp" (so a hump, where the front lifts, does not
stop the car). A car lifted by hand is nearly always tilted, so it never stopped
(17 Nov: "suppressed while tilted"). It was also only checked in FOLLOW and LOST, not
during blocking moves (turns, bypass, test drive).

Now (`vehicle_controller/pickup.c`, host-tested): picked up = every IR sensor dark for
`PICKUP_DARK_MS` (400) while level or tilted beyond `PICKUP_TILT_DEG` (12; the ramp
tilts ~5), or for `PICKUP_MAX_DARK_MS` (1200) at any tilt (no hump keeps every
sensor dark that long). Checked every 10 ms in FOLLOW / LOST / AVOID and inside
every blocking move (through `controller_abort_requested`), so a lift also stops a
turn or the bypass. Stop reason renamed `STOP_OFF_TRACK` -> `STOP_PICKED_UP` (same
value 3, so no frame change; the decoder shows PICKED_UP); the console prints
"PICKED UP: motors stopped (end of demo)". Line status gained a `dark` bit (the last
spare). 185 checks. Not yet tried on the car.

## 2026-11-17 - Track: compass turns, obstacle detour, barcode A/S, junctions

All tested on the track with tools/live.py; recordings in logs/ (not in git).

**Turns (all of them: detour, junction, U-turn).** Spin turns slip on the foam
mat, so wheel counts gave anything from ~45 to ~120 deg, and right turns only
~75 deg (turn test, live.py keys l / r / u). Fixes, in order:
- Every blocking move now waits until both wheels have stopped
  (`motion_settle`): the one-command queue overwrote the STOP, the speed PID
  integrals were never reset, and after a spin the car kept turning 30-40 deg.
- Turns are checked after stopping and nudged slowly to within 3 deg
  (`TURN_TOLERANCE_DEG`, `TURN_FIX_*`).
- **Turns now steer by the compass** (LSM303 magnetometer, `TURN_USE_COMPASS`):
  hand test on the mat after hard-iron correction (`MAG_CENTRE_*`,
  `MAG_RADIUS_*`) read +91/+91/+89/+90 deg per quarter turn. Wheel counts
  (`TURN_SCALE_LEFT/RIGHT`, right 1.2) are the fallback. The compass heading
  drifts while driving across the mat (the field varies by place), so only
  on-the-spot turns use it.

**Obstacle detour.** Width now measured right (10 cm obstacle reads 10 cm,
`OBSTACLE_BEAM_HALF_DEG` 15). 90 deg turns; sideways = edge + `BYPASS_MARGIN_MM`
(90) + half the car; forward = distance + depth (12 cm) + margin +
`US_TO_AXLE_MM` + `CAR_REAR_OVERHANG_MM` (70 + 50, ESTIMATES: the car turns
about its rear axle and hit the obstacle with its back). A leg stops if
anything is closer than 12 cm ahead. Last turn back = turn until the line is
seen (`motion_turn_until`). Remote STOP aborts any move (`controller_request_stop`).
Detour reported working on the track.

**Barcodes.** F (narrow ~6 mm) reads reliably. The A sheet (~4.4 mm) and S
(~3.2 mm) are smaller prints: with the old sensor the A's narrow white gaps read
grey (1200-2100, white 300), so bars merged. Speed made no difference (50 vs 100
mm/s). Not a decoder setting: the decoder measures the bar width each pass
(1-19 mm). The team fitted a different IR sensor, turned so its two eyes sit
across the car, at a height that still clears the ramp: white ~200-300, black
~3000-4000, and **A and S then read in test drives**. Decoder changes:
- 15-bar fallback: peaks split into groups at big gaps (a mark before the
  sheet), runs of 16 with one peak skipped, quick pass then refine; plus a
  darkness score (wide bars read darker) to tell A from O / R. Real track
  captures of F and A are host tests (`g_track_f`, `g_track_a`).
- `BARCODE_END_COUNTS` 80 -> 160 (50 mm): on small prints the thin bars read
  faint and *S* has ~32 mm (*A* ~44 mm) with only thin bars, so the capture was
  cut in two.
- Lowering the old sensor made white read 800-1650 (too close): keep the height
  where white reads lowest.

**Junctions.** A read 'A' but the car went straight over the + crossing:
`JUNCTION_CONFIRM_MM` 12 -> 5 (a crossing met ~20 deg off is black on both line
sensors for only ~9 mm). Not yet re-tested.

**Telemetry / tools.** Live frame now 19 bytes with the raw compass (mag x, y).
Events wait in the queue until sent (a full output buffer dropped
"BARCODE read 'S'"). live.py: panels per rubric item, compass heading, turn
test keys, re-subscribes after a broker restart, shows the letter from the
recording if the event is lost. Idle: LED 2 = barcode sensor (white / red).
Console `m` prints the raw compass.

**Known issues.** Unplugging USB restarts the car (power dip): wait for car
ONLINE. The amqtt broker sometimes keeps a dead connection after the car
restarts: restart the broker. Pick-up stop (rubric item) is suppressed while
tilted; not fixed (fixed 21 Nov, see above).

158 host checks, 0 BARR-C findings, clean build.

## 2026-11-10 - Track day: live WiFi view, barcode F, sharp curve, obstacle bypass

All of this was tuned on the real track with the car unplugged, from the new live
dashboard (`tools/live.py`, logs in `logs/<date_time>/`).

**Live view over WiFi.** New binary MQTT frames (minimum-bit, host-tested, decoded in
`tools/decode_frames.py`): `.../f` live frame at 20 Hz (16 bytes: raw IR x3, line
error, speeds, distance, roll/lift, obstacle), `.../bc` each barcode capture in 12-bit
parts, `.../br` its raw 2 ms samples with both wheels' count deltas (20 bits each,
`packed_barcode_raw_t`). WiFi power saving is off (it held messages back for seconds).
Events are sent at QoS 1 (a WiFi blip lost an OBSTACLE event).

**Barcode.** The track sheet is `*F*` (photo). Findings, in order:
- Contrast is high on the track (white ~400, bars 2600-4000), so the trigger was never
  the problem. Lowering `BARCODE_TRIGGER` to 400 made the foam (reads up to ~1100)
  start captures that never ended and kept the car in barcode mode (slow, half
  steering, no search) - it then failed the curve. Back to 700, and a capture now always
  ends after the 1024 bins or `BARCODE_MAX_MS` (8 s).
- The car lost the line over the barcode and its search spin swept the sensor across
  the bars. While a capture is running: `BARCODE_SPEED_MM_S` 80 (was 120), steering x
  `BARCODE_STEER_FACTOR` 0.5, and a lost line is crossed straight (search afterwards).
- At 80 mm/s the thin bars read nearly as dark as the thick ones, so the thick-bar
  decoder can't pick its 6 bars. New fallback in `barcode_scan.c`: fit every letter's 15
  bar centres (both directions, ratio 2.2-3.6, quadratic speed change) to every run of
  15 peaks in a row; accept within 0.30 narrow units and 0.08 better than any other
  letter. Track runs: F at 0.20/0.20/0.28, next letter 0.30-0.38. Not used on captures
  binned by time (a held car read noise as 'O'). Real track capture added as a host
  test (`g_track_f`). Result on the car: **F on every run** (4/4, then 2/2).
- A turn correction for the sensor's offset from the axle centre
  (`BARCODE_SENSOR_LEFT_MM`) was added but left at 0: replaying raw captures with
  offsets -60..120 mm did not help (the spin was the cause).
- Two short beeps while driving: high = hump, low = barcode not decoded; one short
  high beep = letter read.

**Humps.** ~25 false "HUMP" beeps while idle/handled: side-ramp events now need 20 mm
of wheel travel (`HUMP_LIFT_MIN_LENGTH_MM`).

**Sharp curve.** In the circle the error sat at -14/15 with full steering and the line
slid out. `SHARP_CORNER_START` 0.6 / `SHARP_CORNER_MIN` 0.5: slow down only above 60 %
error (to half speed at full error), steering unchanged. The car then held the circle.
(See docs/tuning_history.md.)

**Obstacle bypass** (first real runs; side choice was right every time):
- A 10 x 10 cm obstacle scanned as 32 cm wide and the square detour went 33 cm out and
  48 cm on, then off the mat (it took the mat edge, all sensors ~4000, for the line).
  `OBSTACLE_BEAM_HALF_DEG` 0 -> 15 (now reads 10 cm wide), `BYPASS_MARGIN_MM` 100 -> 50
  (40 felt too tight), `OBSTACLE_DEPTH_MM` 200 -> 120. 45 deg diagonal turns were tried
  (`BYPASS_ANGLE_DEG`) but the team prefers 90.
- Turns at 120 mm/s spun ~190 deg/s and slid past 90 on the foam:
  `BYPASS_TURN_SPEED_MM_S` 60.
- A remote STOP was ignored for 6 s during the bypass (the STOP event waits in the
  queue behind the blocking move): telemetry now calls `controller_request_stop()`,
  which aborts any move at once.
- After the bypass the blind 90 deg turn left both sensors beside the line, and the line
  crossing had started a barcode capture (slow mode again). Now the last turn is
  `motion_turn_until()` the line is seen (45-120 deg), and `barcode_cancel()` drops the
  capture when the bypass ends. Flashed, not yet run.

156 host checks, 0 BARR-C findings, clean build.

## 2026-11-05 — Box beside the bottle, on the car

New firmware on the car. Bottle alone: 22 cm, both sides open, LEFT (smaller move).
Box 10-15 cm to the LEFT of the bottle: a 45 cm reading at +10 deg shows the gap, the
box is a separate object, left BLOCKED (5 cm), RIGHT. Box to the RIGHT, level with the
bottle: one continuous wall of echoes (the wide beam fills a 10-15 cm gap at 23 cm),
so bottle + box are one 20 cm obstacle and the car goes LEFT. Right answer: a gap
under 26 cm is too narrow for the car anyway. All three are host tests. That scan
still said "right open" although the box ran to the end of the sweep (-45 deg):
nothing was known beyond it. Now an obstacle that reaches an end of the scan makes
that side BLOCKED ("goes past the end of the scan"). 142 checks.

## 2026-11-05 — Box beside the bottle

The "+45 deg object" was the laptop (left side BLOCKED was right), and the "blocked"
right side in one scan was the box lid lying flat (below the beam). With the laptop
behind the car: bottle alone -> both sides open; bottle (28 cm) with the box standing
10-15 cm to its right (35 cm at -30, 30 cm at -45) -> merged into one 25 cm obstacle,
because neighbours up to 8 cm apart counted as the same object. The side was still
LEFT, but by luck. Now: neighbours more than 5 cm apart are different objects, and the
scan adds 5-deg steps between any two 15-deg readings that differ by more than 3 cm
or where one sees something and the other not (not just beyond the outer edges).
Replayed: right side blocked (7 cm gap), LEFT. 137 checks.

## 2026-11-05 — Obstacle widths: box vs bottle

Widths from photos with an EZ-Link card (8.56 cm) as scale: bottle ~8 cm (10 cm at the
top), box ~28 cm. Scans: the box at 33 cm echoed -30..+10 deg (with the edges half-way
to the next angle out: 26 cm, right); the bottle at 25 cm echoed -25..+5 deg (17 cm:
a round surface echoes over a wider angle). One beam correction cannot fit both, and
the 18 deg one (fitted to a bottle merged with something at +30 deg) shrank the box,
so: edges half-way to the next angle, no beam correction (round things read wide,
which only widens the bypass). Both sides free -> the side needing the smaller
sideways move (write-up: minimise deviation). Something at ~30 cm, +45 deg (20 cm
ahead, 20 cm left) is in every scan: to identify. A scan with the right side "fully
blocked" showed no echoes there (flat surfaces at an angle reflect the sound away):
to check with a photo. 134 checks.

## 2026-11-05 — Scan test on the car

First scan: obstacle ahead at 23-31 cm (-15..+25 deg), plus 12-14 cm at +30/+40 deg,
probably the car's own wire loop on the left of the sensor. The profile took that
12 cm point as "the obstacle" (nearest anywhere), width 0, and chose LEFT: the
nearest-anywhere rule is wrong, to be changed to the object in the car's path. Second
scan: the sensor swung into the bottom of the Pico board above it and came off. Added
`console.py servo <deg>` (console `v`) to find how far it can turn each way. Then
more headroom above the sensor and tidier wires: a clear scan shows only a wall ~83 cm
to the right (the 12-14 cm readings are gone), and a 3-5 cm water bottle at ~23 cm
echoed from -15 to +30 deg (the beam is wide), which the old code called 19 cm wide.
New profile: the obstacle is the nearest echo within +-15 deg of straight ahead;
each edge is moved in by 18 deg of beam spread (the bottle now reads 4 cm); the
clearance on each side is the sideways gap to the nearest other echo no more than
30 cm beyond the obstacle; a side under 26 cm (10 cm margin + 16 cm car) is
blocked; the bypass goes to the free or wider side, and the car stops if both are
blocked. The profile is now 7-bit distance/width + 2 blocked bits (28 bits, still one
event). All three scans are host tests (131 checks).

## 2026-11-05 — Obstacle avoidance: what exists, scan test

Write-up (Buddy 5): coarse scan, fine scan around the obstacle, profile (location,
width, closest point, left/right clearance), plan (stop / continue / turn left / turn
right / reverse and reattempt), then find and follow the original line again. The
firmware already does detect (20 cm ahead, 3 pings), stop, coarse scan -45..+45 every
15 deg, 5-deg fine steps beyond each edge, profile (closest, width, edges, side with
more clearance), bypass (90 deg out, sideways past the edge + 10 cm + half the car,
90 deg back, past the obstacle, 90 deg in, drive until a line sensor sees the line,
turn onto it). Bypass only runs once the motion self-calibration has passed (the
turns need the track width); until then the car just waits. Not done: "reverse and
reattempt". New: console `o` / `console.py scan` scans in IDLE without driving and
prints every reading and the profile; every profile (test or real) is published as
an MQTT `OBSTACLE` event (28 bits). Not yet tried on the car.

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
