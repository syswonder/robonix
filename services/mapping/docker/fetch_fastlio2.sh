#!/bin/sh
# SPDX-License-Identifier: MulanPSL-2.0
set -eu

checkout=$(mktemp -d)
trap 'rm -rf "$checkout"' EXIT

fetch_revision() {
    git init -q "$3"
    git -C "$3" fetch --depth=1 "https://github.com/$1.git" "$2"
    git -C "$3" checkout --detach "$2"
}

fetch_revision Livox-SDK/Livox-SDK2 c0796f04c143143899c87a773d9f6b7136453c0b "$checkout/sdk"
cmake -S "$checkout/sdk" -B "$checkout/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$checkout/build" -j "$(nproc)"
cmake --install "$checkout/build"

driver=/ws/src/livox_ros_driver2
fetch_revision Livox-SDK/livox_ros_driver2 21445540f0d100dc86a7e6df312dd70bbdb4afdf "$driver"
cp "$driver/package_ROS2.xml" "$driver/package.xml"

# Preserve the original gitlink without a submodule in the Robonix tree.
fetch_revision enkerewpo/FASTLIO2_ROS2 f516daac08bc46e50e814a2e7d6c8352ed8141bb "$checkout/slam"
for package in interface fastlio2 pgo localizer hba; do
    mv "$checkout/slam/$package" /ws/src/
done
