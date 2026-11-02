# CLAUDE.md: context for AI assistants (and humans) working on this repo

INF2004 Autonomous Robotic Car (team AAI20). Firmware for a **Cytron ROBO PICO +
Raspberry Pi Pico WH (RP2040)** in **C (Pico SDK 2.x) + FreeRTOS** (single core).
Branch `feature/freertos-firmware`: a complete, working implementation of all five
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
   git clone -b feature/freertos-firmware https://github.com/nigelng03/INF2004-AAI20.git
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
   `sh tests/host/run_host_tests.sh`, which must print `0 failed` (78 checks).
6. Python tools (optional): `python -m pip install --user pyserial paho-mqtt amqtt`
   - `python tools/console.py s`: status snapshot from the running car over USB
     (`r` = raw IR values, `w` = test the flash save). Read-only: never moves the car.
   - `python tools/decode_frames.py live <broker-ip>`: decode the car's MQTT frames.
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
| `rtos/` | `main.c` (task creation, safety hooks), `packed.h` (all bit-packed records), `faults.c` (shared fault bitmask), `console.c`, `FreeRTOSConfig.h`, `lwipopts.h` |
| `vehicle_controller/` | `controller.c`: state machine, buttons, calibrations, junction/barcode/obstacle handling |
| `subsystems/buddy1_wifi_telemetry/` | WiFi + MQTT task, binary frame packing (`frame.c`) |
| `subsystems/buddy2_motion_control/` | motors, encoder ISR, PID task, blocking moves; calibration maths |
| `subsystems/buddy3_line_barcode/` | line task + pure line logic; barcode ISR/task + Code 39 decoder |
| `subsystems/buddy4_imu_terrain/` | IMU task (LSM303DLHC/LSM303D/MPU6050), hump detector |
| `subsystems/buddy5_obstacle_avoidance/` | ultrasonic (echo ISR), calm servo, scan profile, bypass |
| `drivers/board/` | GPIO IRQ dispatcher, NeoPixel (PIO) + buzzer + buttons (`ui.c`), flash storage, `platform.h` (critical sections) |
| `drivers/imu/` | bit-banged I2C (the IMU cable has SDA/SCL crossed vs hardware I2C0) |
| `tests/host/` | PC unit tests for the pure modules |
| `tools/` | build/flash script, USB console, MQTT decoder, broker config |

Subsystem files currently contain their own low-level driver code (e.g. the PWM motor
code is in `motion.c`). Splitting more into `drivers/` is fine, but keep it building.

## Rules for changing the code
- **Minimum-bit data representation is a course requirement.** New shared data goes in
  `rtos/packed.h` as a bit-field record sized to its range, with a `_Static_assert`.
  Faults are bits in the shared mask (`faults_set/clear`). MQTT payloads stay binary
  (`frame.c`, explicit shifts; update `tools/decode_frames.py` and the host test too).
- **Sharing**: one writer per packed record (`packed_publish` / `packed_read`). A
  read-modify-write on shared data goes inside `critical_enter/exit`. ISR -> task only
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
  red stopped. Double high beep = hump.
- Calibrations are stored in flash on the car: reflashing keeps them.

## Status (2026-11-03)
Verified on the car: line following on the full figure-8 track incl. X-crossings,
obstacle stop (5/5), off-track stop, bounded line search, IMU (1.00 g, axes), motor
check, flash-stored calibration, WiFi + MQTT both directions (14-byte telemetry at 2 Hz,
1-byte commands).

## Open decisions / next work
1. **RTOS choice**: the team README says **µT-Kernel**; this branch uses **FreeRTOS**
   (Lab 5). Confirm which the course/team requires before building more.
2. **Barcodes**: move the barcode IR sensor to the RIGHT side, lower it to 3-8 mm,
   tune its trimmer, then test on the `Z`/`Y` sheets. Find out what the letters mean.
3. **Motion self-calibration spin step** has not passed yet (TRACK_WIDTH is the 120 mm
   default), so obstacle **bypass is disabled** until it does (the car just pauses).
4. Check that false hump detections are gone after the latest fix.
5. Corners: the line occasionally slips out in tight corners (recovers via the search).
