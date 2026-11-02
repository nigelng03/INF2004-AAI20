# Logbook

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
