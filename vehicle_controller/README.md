# INF2004 Autonomous Robotic Car

## Project Overview

This repository contains the software for the INF2004 Autonomous Robotic Car project.

The robot will use a Raspberry Pi Pico / Robo Pico platform and will operate autonomously using onboard sensors and embedded software.

The system is divided into five main subsystems:

1. WiFi Communication and Telemetry
2. Motion Control
3. Line Following and Barcode Detection
4. IMU and Terrain Monitoring
5. Obstacle Detection and Avoidance

The final system will integrate these subsystems through a central vehicle controller.

---

## Repository Structure

```text
INF2004-AAI20/
├── docs/                    Project documentation
├── drivers/                 Low-level hardware drivers
├── rtos/                    RTOS-related code and task setup
├── subsystems/
│   ├── buddy1_wifi_telemetry/
│   ├── buddy2_motion_control/
│   ├── buddy3_line_barcode/
│   ├── buddy4_imu_terrain/
│   └── buddy5_obstacle_avoidance/
├── tests/                   Hardware and subsystem tests
├── vehicle_controller/      Mission state and subsystem coordination
├── CMakeLists.txt           CMake build configuration
├── LOGBOOK.md               Development log
└── README.md