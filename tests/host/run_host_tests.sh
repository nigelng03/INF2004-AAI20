#!/bin/sh
# PC unit tests for the pure (hardware-free) modules. Needs any gcc
# (Windows: MSYS2/MinGW, macOS: Xcode command line tools, Linux: build-essential).
#   sh tests/host/run_host_tests.sh
cd "$(dirname "$0")/../.." || exit 1
mkdir -p build_host
gcc -std=c11 -Wall -Wextra -Werror -DHOST_TEST \
    -Iconfig -Irtos -Idrivers/board \
    -Isubsystems/buddy1_wifi_telemetry -Isubsystems/buddy2_motion_control \
    -Isubsystems/buddy3_line_barcode -Isubsystems/buddy4_imu_terrain \
    -Isubsystems/buddy5_obstacle_avoidance -Ivehicle_controller \
    tests/host/host_tests.c vehicle_controller/pickup.c \
    subsystems/buddy3_line_barcode/code39.c subsystems/buddy3_line_barcode/line_logic.c \
    subsystems/buddy3_line_barcode/barcode_scan.c \
    subsystems/buddy4_imu_terrain/hump.c \
    subsystems/buddy5_obstacle_avoidance/obstacle_profile.c \
    subsystems/buddy2_motion_control/motion_calc.c \
    subsystems/buddy1_wifi_telemetry/frame.c rtos/faults.c \
    -lm -o build_host/host_tests && ./build_host/host_tests
status=$?

# BARR-C:2018 automated scan (rules a script can check; see
# docs/coding_standard.md). Needs Python 3: py, python3 or python.
PY=""
for candidate in "py -3" python3 python; do
    if $candidate --version >/dev/null 2>&1; then PY="$candidate"; break; fi
done
if [ -n "$PY" ]; then
    $PY tools/barr_check.py || status=1
else
    echo "barr_check skipped: Python 3 not found"
fi
exit $status
