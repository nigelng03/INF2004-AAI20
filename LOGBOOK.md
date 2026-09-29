# Logbook

## 2026-09-29 — Repository structure refined per confirmed Buddy allocation

Refined the repository structure to reflect the confirmed modular Buddy allocation. Hardware drivers, subsystem logic, RTOS coordination, and vehicle-level control have been separated into distinct directories (`drivers/`, `subsystems/`, `rtos/`, `vehicle_controller/`) to support independent development by each Buddy and later integration. Expanded `drivers/` into per-component folders (motor, encoder, ir_sensor, imu, ultrasonic, servo, wifi), standardized the five `subsystems/buddyN_*` folders, mirrored the structure under `tests/`, and added placeholder documentation pages under `docs/`. No implementation code, pin assignments, RTOS task definitions, or build configuration were added — structure only.
