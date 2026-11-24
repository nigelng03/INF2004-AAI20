# CLAUDE.md: context for AI assistants (and humans) working on this repo

INF2004 Autonomous Robotic Car (team AAI20). Firmware for a **Cytron ROBO PICO +
Raspberry Pi Pico WH (RP2040)** in **C (Pico SDK 2.x) + FreeRTOS** (single core).
Branch `darius-robocar` (the team's working branch from 2026-11-04; it started from
`feature/freertos-firmware`): a complete, working implementation of all five
Buddy subsystems + the vehicle controller, tested on the team's real car.
Read `docs/` for detail: `architecture.md`, `interfaces.md`, `pin_layout.md`,
`hardware.md`, `requirements.md`, `tuning_history.md`.

## Set up a new PC (do this, don't rely on anyone else's build)
1. Install **VS Code** + the **Raspberry Pi Pico** extension. Create or open any Pico
   C project once, so it downloads the SDK 2.x, ARM toolchain, CMake, Ninja, picotool
   and pioasm into `~/.pico-sdk` (Windows: `C:\Users\<you>\.pico-sdk`).
2. Clone, then fetch the FreeRTOS submodule (`lib/FreeRTOS-Kernel`), tested on Windows:
   ```sh
   git config --global core.longpaths true   # Windows only, once: FreeRTOS has paths > 260 chars
   git clone -b darius-robocar https://github.com/nigelng03/INF2004-AAI20.git
   cd INF2004-AAI20
   git submodule update --init               # NOT --recursive / --recurse-submodules
   ```
   Don't use `--recurse-submodules`: it also tries FreeRTOS's own nested
   community-ports submodule, which isn't needed and fails on Windows.
   (`tools/build.sh` also runs the submodule init for you if it's missing.)
3. Build: `sh tools/build.sh` -> `build/robocar.uf2`. On Windows use **Git Bash**.
   The script finds the newest SDK/toolchain versions in `~/.pico-sdk` by itself.
   Use `sh tools/build.sh clean` after changing CMakeLists.txt or moving files.
4. Flash (car on USB): `sh tools/build.sh flash`. If the Pico runs something without
   USB reset support, hold BOOTSEL while plugging in and copy the .uf2 to the RPI-RP2 drive.
5. PC unit tests (no hardware; needs any gcc, e.g. MSYS2 on Windows):
   `sh tests/host/run_host_tests.sh`, which must print `0 failed` (156 checks) and
   `0 finding(s)` from the BARR-C scan (`tools/barr_check.py`, needs Python 3).
6. Python tools (optional): `python -m pip install --user pyserial paho-mqtt amqtt`
   - `python tools/console.py s`: status snapshot from the running car over USB
     (`r` = raw IR values, `w` = test the flash save, `b` = last barcode capture:
     thick bars found and the decoded letter). Read-only, except `t` (below).
   - **Barcode test drive**: press **GP20 and GP21 together** and let go (no laptop
     needed), or `python tools/console.py t watch`. With the car IDLE it
     beeps 3 times, drives 35 cm straight ahead at 100 mm/s (no line needed) and
     stops; any button stops it early. Put the L sensor 2-3 cm before a barcode sheet:
     the wheels turn, so it reads by wheel distance like on the track. (Hand pushes
     slide on the gearboxes, so they only read when very even.)
   - `python tools/console.py watch`: stream everything the car prints until Ctrl+C.
   - `python tools/console.py imu` (or `imu 8` for 8 s): 3 s of pitch, roll and
     one-wheel lift (every 20 ms), shown live and saved to `imu_<time>.txt`.
   - `python tools/console.py scan`: obstacle scan test (car IDLE, nothing moves but the
     servo): every ultrasonic reading -45..+45 deg and the profile (closest, width,
     edges, bypass side); the profile also goes out as an MQTT `OBSTACLE` event.
   - `python tools/console.py servo 30`: turn the ultrasonic slowly to 30 deg left
     (`servo -30` right, `servo 0` straight), to check it clears the board above it.
   - `python tools/console.py imulog`: the 6 s of tilt the car recorded during its last
     test drive (GP20 + GP21, no USB needed while it drives), saved the same way.
     The car also prints `HUMP (one wheel, side ramp) peak N mm ...` when a ramp ends.
   - `python tools/console.py dump`: save the last barcode capture (one reading per
     wheel count) to `dump_<time>.txt`; `capture` records all IR sensors + wheel
     counts for 8 s. Use `py -u` on Windows Git Bash so messages appear at once.
   - Barcode hand test: car IDLE, barcode sheet flat on a white surface, bars across the
     car; push the car (wheels on the table) steadily over the whole barcode. The
     reading is by wheel distance, so speed does not matter, but the wheels must turn.
     One high beep = decoded, two low beeps = looked like a barcode but did not decode.
     Then `console.py b` shows what was seen.
   - `python tools/decode_frames.py live <broker-ip>`: decode the car's MQTT frames.
   - **`python tools/live.py`** (2026-11-10, panels 2026-11-17): live wireless dashboard over WiFi/MQTT, no
     USB needed. Shows state, raw IR sensors, line error, wheel speeds, roll/lift,
     obstacle distance (20 Hz `.../f` frame), a `BARCODES READ:` line and the event list.
     Keys: `g` START, space STOP (aborts any move at once), `k` set the examiner's
     barcode list, e.g. `M L, Q L, X R, B U` (letter + L/R/S/U; kept on the broker),
     `l`/`r`/`u` turn test
     (car IDLE), `q` quit. Idle LED 2 = barcode sensor (white / red). Everything is saved
     in `logs/<date_time>/` (git-ignored): `live.csv`, `events.txt`, every barcode
     capture (`barcode_*_<letter>.txt`, same format as `console.py dump`) and its raw
     2 ms samples with both wheel counts (`barcode_*_raw.csv`). Needs the broker running
     and `wifi_secrets.h` (step 7). This is how the 2026-11-10 tuning was done: run the
     car unplugged, then read the logs.
7. WiFi/MQTT (optional): copy `subsystems/buddy1_wifi_telemetry/wifi_secrets_example.h`
   to `wifi_secrets.h` in the same folder (it is **git-ignored: never commit it**), and
   fill in a **2.4 GHz WPA2-Personal phone hotspot** (SIT-WIFI won't work) and the IP
   of the laptop running the broker on that hotspot. Start the broker with
   `tools/start_broker.cmd` (Windows) or `amqtt -c tools/broker.yaml`. Rebuild with `clean`.
   Without wifi_secrets.h the firmware builds fine with telemetry compiled out.

## Folder map (team structure)
| Folder | Contents |
|---|---|
| `config/config.h` | **Every pin and tunable.** Values marked MEASURED belong to the team's car |
| `rtos/` | `main.c` (task creation, safety hooks), `packed.h` (all bit-packed records + `float32_t`), `faults.c` (shared fault bitmask), `console.c`, `FreeRTOSConfig.h`, `lwipopts.h` |
| `vehicle_controller/` | `controller.c`: state machine, buttons, calibrations, junction/barcode/obstacle handling |
| `subsystems/buddy1_wifi_telemetry/` | WiFi + MQTT task, binary frame packing (`frame.c`) |
| `subsystems/buddy2_motion_control/` | motors, encoder ISR, PID task, blocking moves; calibration maths |
| `subsystems/buddy3_line_barcode/` | line task + pure line logic; barcode task (analog, by distance) + `barcode_scan.c` decoder |
| `subsystems/buddy4_imu_terrain/` | IMU task (LSM303DLHC/LSM303D/MPU6050), hump detector |
| `subsystems/buddy5_obstacle_avoidance/` | ultrasonic (echo ISR), calm servo, scan profile, bypass |
| `drivers/board/` | GPIO IRQ dispatcher, NeoPixel (PIO) + buzzer + buttons (`ui.c`), flash storage, `platform.h` (critical sections) |
| `drivers/imu/` | bit-banged I2C (the IMU cable has SDA/SCL crossed vs hardware I2C0) |
| `tests/host/` | PC unit tests for the pure modules |
| `tools/` | build/flash script, USB console, MQTT decoder, broker config |

Subsystem files currently contain their own low-level driver code (e.g. the PWM motor
code is in `motion.c`). Splitting more into `drivers/` is fine, but keep it building.

## Rules for changing the code
- **BARR-C:2018 coding standard is a course requirement.** Read
  `docs/coding_standard.md` (rules, naming prefixes, deviations) and start new
  files from `docs/templates/`. Signed values go into unsigned bit-fields with
  `packed_to_field()` / `packed_sign_extend()`. `tools/barr_check.py` must
  report `0 finding(s)`; it runs at the end of the host test script.
- **Minimum-bit data representation is a course requirement.** New shared data goes in
  `rtos/packed.h` as a bit-field record sized to its range, with a `_Static_assert`.
  Faults are bits in the shared mask (`faults_set/clear`). MQTT payloads stay binary
  (`frame.c`, explicit shifts; update `tools/decode_frames.py` and the host test too).
- **Sharing**: one writer per packed record (`packed_publish` / `packed_read`). A
  read-modify-write on shared data goes inside `platform_critical_enter/exit`. ISR -> task only
  through FreeRTOS FromISR primitives. Don't call FreeRTOS from an ISR before the
  scheduler starts.
- All GPIO interrupts go through `gpio_irq_attach()` (the SDK allows one callback).
- Pins and tunables only in `config/config.h`. Change **one** tuning value at a time and
  record the result in `docs/tuning_history.md`; several "obvious" improvements made
  the car worse (see that file).
- Pure logic (no hardware) belongs in a pure module with a host test in `tests/host/`.
- After any change: `sh tests/host/run_host_tests.sh` and `sh tools/build.sh` must both
  pass with **no warnings** (`-Wall -Wextra`), then test on the car.
- Never commit `wifi_secrets.h`, `build*/`, or `.uf2` files (see `.gitignore`).

## Using the car
- Power switch ON. Idle LEDs: blinking **yellow** = line calibrated, **red** = calibrate first.
- **GP21**: line calibration. Car on the line, slide it side to side for 6 s (blue), then green + long beep.
- **GP20**: drive (3 beeps). Line between the MIDDLE and RIGHT sensors, IR-sensor end first.
- **Hold GP21 2 s**: motion self-calibration (wall approach, then spin on a long straight).
  At step 1, GP21 instead of GP20 keeps the measured distance and skips to the spin.
- **Hold GP20 2 s** (wheels lifted): motor check.
- Any button while driving = stop. LEDs: green follow, cyan searching, purple obstacle,
  red stopped. Double high beep = hump or side ramp (one 300 ms beep when IDLE).
- Calibrations are stored in flash on the car: reflashing keeps them.

## Status (2026-11-17)
Verified on the car: line following on the full figure-8 track incl. X-crossings,
obstacle stop (5/5), off-track stop, bounded line search, IMU (1.00 g, axes), motor
check, flash-stored calibration, WiFi + MQTT both directions (14-byte telemetry at 2 Hz,
1-byte commands).
2026-11-10 on the real track (details: LOGBOOK.md):
- **Barcode**: the track's `*F*` sheet reads **F on every GP20 run** (4/4, then 2/2)
  at 80 mm/s, via the new 15-bar position fallback in `barcode_scan.c`. A-D sheets
  were not available, so the junction turn after A/B/C/D is still untested.
- **Sharp curve (the circle)**: completes it with the sharp-corner slowdown.
- **Obstacle bypass**: detects (10 cm obstacle reads 10 cm wide with
  `OBSTACLE_BEAM_HALF_DEG 15`), picks the side, drives round (~21 cm sideways) and
  finds the line again. Last change (turn back *until the line is seen*, cancel the
  barcode capture after the bypass) is flashed but not yet run.
- Motion calibration passed on the car (0.3097 mm/count, effective track 73.2 mm).
2026-11-17 (details: LOGBOOK.md):
- **Turns steer by the compass** (spin turns slip on the foam). Hard-iron
  correction measured on the mat (`MAG_CENTRE_*` in config.h): redo it if the
  IMU or motors move (console `m` or live.py compass readout, four hand quarter
  turns). Turn test: live.py keys `l` / `r` / `u` with the car IDLE.
- **Obstacle detour works on the track** (90 deg turns, width measured right).
- **Barcodes**: F, A and S read in test drives with the new barcode sensor
  (turned eyes-across, height where white reads lowest but clears the ramp).
- **Junction after A/B/C**: was missed at a + crossing; confirm distance now
  5 mm. Re-test the left turn after A.
- **Pick-up stop** (21 Nov, not yet tried on the car): lifting the car stops the
  motors within 0.4 s (level or tilted > 12 deg) or 1.2 s (slightly tilted), in any
  moving state and during turns / bypass; stop reason PICKED_UP. Settings
  `PICKUP_*` in config.h, logic in `vehicle_controller/pickup.c`.

## Open decisions / next work
1. **RTOS choice**: the team README says **µT-Kernel**; this branch uses **FreeRTOS**
   (Lab 5). Confirm which the course/team requires before building more.
2. **Barcodes**: test an **A/B/C/D** sheet on the track (only F was available): the
   letter must read and the car must turn at the next junction (`SENSOR_TO_AXLE_MM`
   140 is a guess; the junction turn uses `TURN_SPEED_MM_S` 120, which overshot 90 deg
   in the bypass, see item 6). Cables: barcode sensor on **Grove 5**, right line
   sensor on **Grove 7**. Confirm the A-D table.
3. **Obstacle bypass**: run the latest version (align-until-line, barcode cancel);
   tune `BYPASS_MARGIN_MM` (50), `OBSTACLE_DEPTH_MM` (120), `BYPASS_TURN_SPEED_MM_S`
   (60) one at a time. "Reverse and reattempt" is not done.
4. Humps/side ramp: `HUMP_TRACK_MM` is still 0, so the height uses the motion
   calibration's *effective* track (73.2 mm), not the real tyre spacing: measure tyre
   centre to tyre centre and set it. Events now need 20 mm of wheel travel (no more
   beeps when the car is picked up). A 54 mm "hump" was still logged once while
   driving: check with `console.py imu` over the ramp.
   Side ramp (one wheel, 2026-11-04): lift = track x tan|roll|. Read 11 mm on a test
   drive over the team's ramp (9.2-9.7 mm by hand).
   Uses the motion track width, still the 120 mm DEFAULT until the spin step passes:
   measure tyre centre to tyre centre and set `HUMP_TRACK_MM`. Thresholds
   (`HUMP_LIFT_*`, `HUMP_STEADY_DEG`) come from hand pushes only; check them with a
   `console.py imu` recording while the car drives itself over the ramp.
5. Line following: the middle sensor rarely sees the line on this track (median 164,
   white) and the car flips FOLLOW/LOST often; try a line calibration (GP21) on the
   track itself.
6. Turns overshoot at 120 mm/s on the foam (bypass now turns at 60). The barcode
   junction turn and U-turn still use 120.
7. Darius's local work after 2026-11-05 (e.g. `console.py turn`) was not on GitHub
   when this branch was made: merge it with `feature/track-tuning-2026-11-10`.
