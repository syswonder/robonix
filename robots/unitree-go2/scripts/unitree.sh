#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Source this file to use existing checkouts or fetch only missing pinned sources.
_go2_unitree_source() {
    local name="$1" directory="$2" revision="$3"
    if [[ ! -e "$directory" ]]; then
        git init --quiet "$directory" || return
        git -C "$directory" fetch --depth=1 "https://github.com/unitreerobotics/$name.git" "$revision" || return
        git -C "$directory" checkout --quiet --detach "$revision" || return
    fi
    if [[ ! -e "$directory/$4" ]]; then
        echo "Incomplete $name checkout at $directory" >&2
        return 1
    fi
}

_go2_deps="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)/rbnx-build/deps"
export UNITREE_SDK2_DIR="${UNITREE_SDK2_DIR:-$_go2_deps/unitree_sdk2}"
export UNITREE_ROS2_DIR="${UNITREE_ROS2_DIR:-$_go2_deps/unitree_ros2}"
_go2_unitree_source unitree_sdk2 "$UNITREE_SDK2_DIR" 21d0a3b2c46ee48c8fdf2783becb6be3beb0a59b CMakeLists.txt || return
_go2_unitree_source unitree_ros2 "$UNITREE_ROS2_DIR" 668d1ec5a05d1c38d3306bdca7d59f2ba3581a88 cyclonedds_ws/src/unitree/unitree_go || return
unset -f _go2_unitree_source
unset _go2_deps
