# INF2004 Autonomous Robotic Car

## Project Overview

This repository contains the software for the INF2004 Autonomous Robotic Car project.

The robot will use a Raspberry Pi Pico / Robo Pico platform and will operate autonomously using onboard sensors and embedded software, built with the Pico C SDK and the µT-Kernel RTOS.

The system is divided into five main subsystems ("Buddies"), each owned by a team member:

1. **Buddy 1 — WiFi Communication and Telemetry**: WiFi communication, MQTT command/status interface, telemetry, and connection recovery.
2. **Buddy 2 — Motion Control**: Motor control, wheel encoders, speed/distance estimation, PID, and encoder-based turns.
3. **Buddy 3 — Line Following and Barcode Detection**: Three IR sensors, line following, junction/barcode detection, barcode decoding, and navigation commands.
4. **Buddy 4 — IMU and Terrain Monitoring**: IMU calibration, hump/terrain monitoring, peak measurement, turn-rate monitoring, and collision events.
5. **Buddy 5 — Obstacle Detection and Avoidance**: Ultrasonic-servo scanning, obstacle profiling, obstacle avoidance, line recovery, and integration coordination.

The final system integrates these subsystems through a shared, system-level `vehicle_controller/`. Buddy 5 is the primary integration owner, but the vehicle controller belongs to the whole robot rather than any single subsystem.

---

## Repository Structure

```text
INF2004-AAI20/
├── drivers/                 Low-level hardware access only
│   ├── motor/
│   ├── encoder/
│   ├── ir_sensor/
│   ├── imu/
│   ├── ultrasonic/
│   ├── servo/
│   └── wifi/
├── subsystems/               Robot behaviours built using drivers
│   ├── buddy1_wifi_telemetry/
│   ├── buddy2_motion_control/
│   ├── buddy3_line_barcode/
│   ├── buddy4_imu_terrain/
│   └── buddy5_obstacle_avoidance/
├── rtos/                     Task scheduling and inter-task communication
├── vehicle_controller/       System-level mission coordination
├── tests/                    Component, subsystem and integration tests
│   ├── drivers/
│   ├── buddy1_wifi/
│   ├── buddy2_motion/
│   ├── buddy3_line_barcode/
│   ├── buddy4_imu/
│   ├── buddy5_obstacle/
│   └── integration/
├── docs/                     Design and hardware documentation
│   ├── hardware.md
│   ├── interfaces.md
│   ├── pin_layout.md
│   └── architecture.md
├── CMakeLists.txt            CMake build configuration
├── LOGBOOK.md                Development log
└── README.md
```

### Layer responsibilities

- **`drivers/`** — Low-level hardware access only (talking directly to motors, encoders, sensors, and peripherals). No subsystem behaviour or algorithms.
- **`subsystems/`** — Robot behaviours built on top of the drivers (line following, motion control, obstacle avoidance, etc.), organized by Buddy ownership.
- **`rtos/`** — Task creation, task priorities, queues, event flags, synchronization, and RTOS-level communication. Kept separate from subsystem algorithms.
- **`vehicle_controller/`** — System-level mission coordination between subsystems (line following, barcode commands, motion control, hump monitoring, obstacle avoidance, telemetry). Shared by the integrated robot, not owned by a single Buddy.
- **`tests/`** — Component, subsystem, and integration tests, mirroring the `drivers/` and `subsystems/` structure.
- **`docs/`** — Design and hardware documentation (hardware, interfaces, pin layout, architecture).

---

## Status

This repository currently reflects **structure only**. Hardware drivers, subsystem logic, RTOS coordination, and vehicle-level control have been separated into their respective directories to support independent development and later integration, but implementation, pin assignments, RTOS task priorities, and build configuration have not yet been confirmed.
