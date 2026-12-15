#!/bin/sh
# arm_check.sh: compile the flight code for the real board's processor and report its size (piece 45).
# Needs the ARM compiler:   sudo apt install gcc-arm-none-eabi libstdc++-arm-none-eabi-newlib
# Usage: sh tools/arm_check.sh
# For the STM32H7 (Cortex-M7, double-precision FPU). To try the script with the computer's own compiler instead:
#   CXX=g++ ARCH="" SIZE=size sh tools/arm_check.sh
CXX="${CXX:-arm-none-eabi-g++}"
SIZE="${SIZE:-arm-none-eabi-size}"
ARCH="${ARCH-"-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard"}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/build_arm"
if ! command -v "$CXX" >/dev/null 2>&1; then
    echo "arm_check: $CXX not found. Install it with:  sudo apt install gcc-arm-none-eabi libstdc++-arm-none-eabi-newlib"
    exit 2
fi
rm -rf "$OUT" && mkdir -p "$OUT" && cd "$ROOT" || exit 2
SRC="$(ls vehicle/quad/*.cpp | grep -v mixer_build)"
FAIL=0
for f in $SRC; do
    o="$OUT/$(basename "$f" .cpp).o"
    # -Os: small code. No exceptions, no run-time type information, each function in its own section so unused ones can be dropped.
    if ! $CXX -std=c++17 $ARCH -Os -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -fstack-usage \
         -Wall -Wextra -Werror -I vehicle/quad -I hal -I libs -c "$f" -o "$o"; then
        echo "arm_check: $f did not compile"; FAIL=1
    fi
done
[ "$FAIL" = 0 ] || exit 1
echo "arm_check: every flight source compiled. Sizes in bytes (text = code and constants, data + bss = memory):"
$SIZE "$OUT"/*.o
echo "arm_check: the five functions that use the most stack (bytes):"
cat "$OUT"/*.su | sort -t"$(printf '\t')" -k2 -n -r | head -5 | awk -F'\t' '{printf "  %6d  %s\n", $2, $1}'
