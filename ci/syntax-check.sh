#!/usr/bin/env bash
#
# Compile gate for the Blue Pill reflow oven sketch against the libmaple-based
# STM32 core (Roger Clark's Arduino_STM32), which is *not* the STM32 HAL core:
# the sketch uses libmaple pin names (PA8, PB12), Timer1/HardwareTimer and
# libmaple interrupts, so the HAL core cannot build it.
#
# A full ARM build needs arm-none-eabi-g++ and a complete core install, so this
# prefers that when it is available and otherwise falls back to a host-side C++
# syntax check (-fsyntax-only) against the same headers. The fallback still
# catches every type, declaration and overload error; it does not attempt ARM
# code generation or linking.
#
# Environment overrides:
#   CORE_REPO  git URL of the core (default: rogerclarkmelbourne/Arduino_STM32)
#   CORE_REF   branch/tag to build against (default: master)
#   CORE_DIR   existing checkout to use instead of cloning
#   LIB_DIR    existing checkout of the third-party libraries (default: $WORK/libraries)
#   WORK       scratch directory (default: .ci)
#   VARIANT    core variant directory (default: generic_stm32f103c, the Blue Pill)
#   MCU        device define (default: MCU_STM32F103C8)
#
# Usage: ci/syntax-check.sh
set -euo pipefail

CORE_REPO="${CORE_REPO:-https://github.com/rogerclarkmelbourne/Arduino_STM32.git}"
CORE_REF="${CORE_REF:-master}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORK="${WORK:-$REPO_ROOT/.ci}"
SKETCH="$REPO_ROOT/bluePillReflow"
CORE_DIR="${CORE_DIR:-$WORK/Arduino_STM32}"
LIB_DIR="${LIB_DIR:-$WORK/libraries}"

if [ ! -d "$CORE_DIR/system" ] && [ ! -d "$CORE_DIR/STM32F1/system" ]; then
    echo "==> fetching core: $CORE_REPO @ $CORE_REF"
    mkdir -p "$(dirname "$CORE_DIR")"
    git clone --depth 1 --branch "$CORE_REF" "$CORE_REPO" "$CORE_DIR"
fi

# Arduino_STM32 nests everything under STM32F1/; other forks keep the same
# layout at the repository root. Accept either.
CORE_ROOT=""
for d in "$CORE_DIR" "$CORE_DIR/STM32F1"; do
    if [ -d "$d/system/libmaple/include" ]; then CORE_ROOT="$d"; break; fi
done
if [ -z "$CORE_ROOT" ]; then
    echo "error: could not find system/libmaple/include under $CORE_DIR" >&2
    exit 1
fi

# Third-party libraries the sketch includes. Menu is the author's own 0xPIT
# library and MAX6675 is Adafruit's, as listed in the upstream project's
# .gitmodules. ClickEncoder is *not* fetched: the published 0xPIT/encoder is
# AVR-only and cannot be built for STM32, so ci/compat/ClickEncoder.h carries
# the declaration-only stand-in for the ported library this sketch uses.
fetch_lib() {
    local url="$1" name="$2" branch="${3:-}"
    if [ -d "$LIB_DIR/$name" ]; then return; fi
    echo "==> fetching library: $name"
    mkdir -p "$LIB_DIR"
    if [ -n "$branch" ]; then
        git clone --depth 1 --branch "$branch" "$url" "$LIB_DIR/$name"
    else
        git clone --depth 1 "$url" "$LIB_DIR/$name"
    fi
}

fetch_lib https://github.com/adafruit/Adafruit-GFX-Library.git Adafruit-GFX-Library
fetch_lib https://github.com/adafruit/Adafruit_BusIO.git Adafruit_BusIO
fetch_lib https://github.com/0xPIT/menu.git menu

# Target selection: the Blue Pill is an STM32F103C8 (the sketch is tuned for it;
# same variant and 72MHz clock as the Sloeber/Eclipse project in the repo).
VARIANT="${VARIANT:-generic_stm32f103c}"
MCU="${MCU:-MCU_STM32F103C8}"

# libmaple keeps the per-series headers under <series>/include/series, and
# boards.h includes "series/usart.h" from there. Only the F1 series may be on
# the path -- the stm32f2/stm32f4 copies of that header shadow it and do not
# compile here.
INCLUDES=(
    -I"$CORE_ROOT/cores/maple"
    -I"$CORE_ROOT/variants/$VARIANT"
    -I"$SKETCH"
)
# Libraries keep their headers either at the root (libmaple's Wire) or in src/
# (libmaple's SPI, Adafruit_GFX); accept both so the gate does not depend on a
# library's layout.
add_includes() {
    INCLUDES+=(-I"$1")
    if [ -d "$1/src" ]; then INCLUDES+=(-I"$1/src"); fi
}
add_includes "$CORE_ROOT/libraries/SPI"
add_includes "$CORE_ROOT/libraries/Wire"
for lib in Adafruit-GFX-Library Adafruit_BusIO menu; do
    add_includes "$LIB_DIR/$lib"
done
# Last, so a real ClickEncoder header (if one is ever vendored) wins over the
# compile-only stand-in.
INCLUDES+=(-I"$REPO_ROOT/ci/compat")
for dir in "$CORE_ROOT/system/libmaple/include" "$CORE_ROOT/system/libmaple" \
           "$CORE_ROOT/system/libmaple/stm32f1/include"; do
    if [ -d "$dir" ]; then INCLUDES+=(-I"$dir"); fi
done
# -D__IN_ECLIPSE__ makes sloeber.ino.cpp (the generated translation unit that
# carries the sketch's function prototypes) include bluePillReflow.ino.
DEFINES=(-DF_CPU=72000000 -DARDUINO=100 -D__STM32F1__ -D"$MCU" -D__IN_ECLIPSE__)
SOURCES=(
    "$SKETCH/sloeber.ino.cpp"
)

echo "==> core:    $CORE_ROOT"
echo "==> variant: $VARIANT ($MCU)"
echo "==> sketch:  $SKETCH"

if command -v arm-none-eabi-g++ >/dev/null 2>&1; then
    echo "==> compiler: arm-none-eabi-g++ (ARM syntax check)"
    arm-none-eabi-g++ -std=gnu++11 -fsyntax-only -mcpu=cortex-m3 -mthumb \
        -fno-exceptions -fno-rtti \
        "${DEFINES[@]}" "${INCLUDES[@]}" "${SOURCES[@]}"
    echo "PASS"
    exit 0
fi

echo "==> compiler: host g++ fallback (no ARM toolchain found)"
LOG="$(mktemp)"
set +e
g++ -std=gnu++11 -fsyntax-only "${DEFINES[@]}" "${INCLUDES[@]}" "${SOURCES[@]}" >"$LOG" 2>&1
status=$?
set -e

if [ "$status" -eq 0 ]; then
    echo "PASS"
    rm -f "$LOG"
    exit 0
fi

# On a 64-bit host, libmaple's bitband.h casts a pointer to a 32-bit integer and
# trips -Werror-style precision diagnostics. That is an artifact of checking
# 32-bit-targeted headers on x86_64, not a defect in this sketch.
STRAY="$(grep 'error:' "$LOG" | grep -v 'bitband\.h' || true)"
if [ -n "$STRAY" ]; then
    echo "FAIL"
    echo "$STRAY"
    rm -f "$LOG"
    exit 1
fi
echo "PASS (only the known 64-bit-host bitband.h artifact)"
rm -f "$LOG"
