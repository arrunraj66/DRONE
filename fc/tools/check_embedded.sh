#!/bin/sh
# check_embedded.sh: the flight code must stay fit for a microcontroller (piece 45).
# Looks at the sources that go on the board and fails if any of them asks for memory, throws, reads files or prints.
# Usage: sh tools/check_embedded.sh [folder]      (the folder defaults to the one above tools/)
ROOT="${1:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$ROOT" || exit 2
FILES="$(ls vehicle/quad/*.h vehicle/quad/*.cpp | grep -v mixer_build) hal/hal.h hal/gps_sample.h hal/mag_sample.h hal/imu_mount.h hal/mag_mount.h libs/quat.h libs/vec3.h libs/geo.h"
BAD='#include <(string|vector|map|set|deque|list|iostream|fstream|sstream|stdexcept|functional|memory|cstdio|cstdlib|unordered_map|thread|mutex)>|(^|[^A-Za-z_])throw([^A-Za-z_]|$)|(^|[^A-Za-z_])new +[A-Za-z_:]+ *[(\[{;]|malloc|std::string'
if grep -nE "$BAD" $FILES; then
    echo "check_embedded: the lines above do not belong in code that runs on a flight controller"
    exit 1
fi
echo "check_embedded: $(echo $FILES | wc -w) files, nothing that asks for memory, throws, reads files or prints"
