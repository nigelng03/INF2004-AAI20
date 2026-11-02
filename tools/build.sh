#!/bin/sh
# Build the robocar firmware with the toolchain installed by the
# Raspberry Pi Pico VS Code extension (~/.pico-sdk). Works in Git Bash on
# Windows and in a normal shell on macOS/Linux.
#   sh tools/build.sh           -> build/robocar.uf2
#   sh tools/build.sh flash     -> build, then load onto the car over USB (picotool)
#   sh tools/build.sh clean     -> delete build/ first (after moving files / changing CMake)
set -e
cd "$(dirname "$0")/.."

P="${PICO_SDK_HOME:-$HOME/.pico-sdk}"
[ -d "$P" ] || { echo "No $P - install the Raspberry Pi Pico VS Code extension and create/open any Pico project once"; exit 1; }

newest() { ls -1 "$1" 2>/dev/null | sort -V | tail -1; }
newest_dir() { for d in $(ls -1 "$1" 2>/dev/null | sort -V); do [ -d "$1/$d" ] && echo "$d"; done | tail -1; }
SDK_VER=${PICO_SDK_VERSION:-$(newest_dir "$P/sdk")}
TC_VER=$(newest_dir "$P/toolchain")
NINJA_VER=$(newest_dir "$P/ninja")
CMAKE_VER=$(newest_dir "$P/cmake")
PT_VER=$(newest_dir "$P/picotool")
echo "Pico SDK $SDK_VER | toolchain $TC_VER | ninja $NINJA_VER | cmake ${CMAKE_VER:-system} | picotool $PT_VER"

export PICO_SDK_PATH="$P/sdk/$SDK_VER"
export PICO_TOOLCHAIN_PATH="$P/toolchain/$TC_VER"
export PATH="$P/toolchain/$TC_VER/bin:$P/ninja/$NINJA_VER:$P/cmake/$CMAKE_VER/bin:$PATH"

if [ ! -f lib/FreeRTOS-Kernel/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake ] && [ -z "$FREERTOS_KERNEL_PATH" ]; then
    echo "Fetching the FreeRTOS kernel submodule..."
    git submodule update --init lib/FreeRTOS-Kernel
fi

[ "$1" = "clean" ] && rm -rf build
if [ ! -f build/build.ninja ]; then
    # Prebuilt pioasm/picotool from the extension (building pioasm from source
    # with a host gcc like MSYS2 fails on Windows).
    cmake -S . -B build -G Ninja \
        -Dpicotool_DIR="$P/picotool/$PT_VER/picotool" \
        -Dpioasm_DIR="$P/tools/$SDK_VER/pioasm"
fi
ninja -C build
ls -la build/robocar.uf2

if [ "$1" = "flash" ]; then
    PICOTOOL="$P/picotool/$PT_VER/picotool/picotool"
    [ -x "$PICOTOOL.exe" ] && PICOTOOL="$PICOTOOL.exe"
    "$PICOTOOL" load build/robocar.uf2 -fx
fi
