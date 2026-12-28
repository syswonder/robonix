#!/usr/bin/env bash
# Build the pinned turn/continuation changes for the private mapping process.
set -eo pipefail
services="${1:?services directory}"
src="$services/slam_toolbox"
build="$src/rbnx-build/indoor"
dest="$services/robonix/services/mapping/rbnx-build/go2-turn"
cmake -S "$src" -B "$build" -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=OFF -DCMAKE_SKIP_RPATH=ON \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
cmake --build "$build" --target toolbox_common --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
mkdir -p "$dest/lib"
install -m 755 "$build/libtoolbox_common.so" "$build/lib/karto_sdk/libkartoSlamToolbox.so" "$dest/lib"
install -m 644 "$(dirname "$0")/mapping_scan_history.py" "$dest/"
touch "$dest/enabled"
