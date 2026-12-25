#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Foxy uses system Python. Extract its pure Python helper outside this checkout's sources.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
source "$here/deps.lock"
build="$here/../../rbnx-build/native"
repo="$build/src/common_interfaces.git"
if ! git --git-dir="$repo" cat-file -e "$SENSOR_MSGS_PY_COMMIT^{commit}" 2>/dev/null; then
  if [[ ! -e "$repo" ]]; then
    git init --quiet --bare "$repo"
  fi
  git --git-dir="$repo" fetch --no-tags --depth 1 "$SENSOR_MSGS_PY_REPOSITORY" "$SENSOR_MSGS_PY_COMMIT"
fi
mkdir -p "$build/ros-python-deps"
git --git-dir="$repo" archive "$SENSOR_MSGS_PY_COMMIT" sensor_msgs_py/sensor_msgs_py \
  | tar -xf - --strip-components=1 -C "$build/ros-python-deps"
PYTHONPATH="$build/ros-python-deps${PYTHONPATH:+:$PYTHONPATH}" \
  /usr/bin/python3 -c 'from sensor_msgs_py import point_cloud2'
echo "Verified sensor_msgs_py from $SENSOR_MSGS_PY_COMMIT"
