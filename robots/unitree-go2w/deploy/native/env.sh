#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Derive both roots from this file even when launched through the native alias.
GO2_NATIVE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
ROBONIX_SOURCE_PATH="$(cd "$GO2_NATIVE_ROOT/../.." && pwd -P)"
export GO2_NATIVE_ROOT ROBONIX_SOURCE_PATH
export GO2_NATIVE_BUILD="$GO2_NATIVE_ROOT/rbnx-build/native"
export ROBONIX_DEPLOY_DIR="$GO2_NATIVE_ROOT"
export GO2_SDK_PYTHON="${GO2_SDK_PYTHON:-python3.11}"
export RBNX_CODEGEN_PYTHON="$GO2_SDK_PYTHON"
export CYCLONEDDS_SETUP="${CYCLONEDDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="$GO2_NATIVE_ROOT/deploy/native/cyclonedds.xml"
export ROBONIX_PROVIDER_BIND_HOST=127.0.0.1
export ROBONIX_ADVERTISE_HOST=127.0.0.1
export GO2_ALLOW_MOTION=false
export GO2W_JEV_MODEL_URL="${GO2W_JEV_MODEL_URL:-http://127.0.0.1:8765}"
