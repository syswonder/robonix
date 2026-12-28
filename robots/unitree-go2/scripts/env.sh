#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Source in a dedicated shell before using the default Go2 manifest.
ROBONIX_DEPLOY_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
ROBONIX_SOURCE_PATH="$(cd "$ROBONIX_DEPLOY_DIR/../.." && pwd -P)"
export ROBONIX_DEPLOY_DIR ROBONIX_SOURCE_PATH
export ROBONIX_PROVIDER_BIND_HOST=127.0.0.1 ROBONIX_ADVERTISE_HOST=127.0.0.1
export SPEECH_BIND_ADDR=127.0.0.1 MAPPING_ENABLE_VIZ=false
export MAPPING_WEBUI_HOST=127.0.0.1 SCENE_WEB_HOST=127.0.0.1
export GO2_DASHBOARD_BROWSER_VOICE_ENABLED="${GO2_DASHBOARD_BROWSER_VOICE_ENABLED:-0}"
export UNITREE_ROS2_SETUP="${UNITREE_ROS2_SETUP:-$ROBONIX_DEPLOY_DIR/rbnx-build/unitree_ros2/install/setup.bash}"
export UNITREE_SDK2_DIR="${UNITREE_SDK2_DIR:-$ROBONIX_DEPLOY_DIR/rbnx-build/deps/unitree_sdk2}"
export GO2_FUNASR_MODEL_PATH="${GO2_FUNASR_MODEL_PATH:-$ROBONIX_DEPLOY_DIR/.cache/modelscope/models/iic/speech_paraformer-large_asr_nat-zh-cn-16k-common-vocab8404-online}"
export GO2_MAP_ID="${GO2_MAP_ID:-lab_go2}"
export GO2_MAP_MODE="${GO2_MAP_MODE:-localization}"
export SEMANTIC_LANDMARKS_FILE="${SEMANTIC_LANDMARKS_FILE:-config/semantic_landmarks.yaml}"
export SPEECH_BACKEND="${SPEECH_BACKEND:-local}"
export GO2_DASHBOARD_PORT="${GO2_DASHBOARD_PORT:-8092}"
export GO2_RUNTIME_PLACEMENT="${GO2_RUNTIME_PLACEMENT:-workstation-local}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export SEMANTIC_INTENT_EXECUTION_MODE=preview
export ROBONIX_VELOCITY_OUTPUT_TOPIC=/robonix/nomotion/cmd_vel
# Only the supervised indoor launcher supplies an audited motion profile.
GO2_ALLOW_MOTION="${GO2_ALLOW_MOTION:-false}"
if [[ "${GO2_ALLOW_MOTION,,}" =~ ^(1|true|yes|on)$ ]]; then
  echo "The default manifest is passive. Use ./go2 navigation with the supervised indoor profile." >&2
fi
export GO2_ALLOW_MOTION=false GO2_OPERATOR_PRESENT=false GO2_SAFETY_ACK=""

if [[ -n "${GO2_NETWORK_INTERFACE:-}" ]]; then
  [[ "$GO2_NETWORK_INTERFACE" =~ ^[A-Za-z0-9_.:-]+$ ]] || {
    echo "GO2_NETWORK_INTERFACE contains unsupported characters" >&2
    return 1
  }
  export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$GO2_NETWORK_INTERFACE\" priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"
fi

case "$GO2_RUNTIME_PLACEMENT" in
  workstation-local)
    export GO2_SENSOR_SOURCE_MODE=local
    ;;
  workstation-full-nx-sensors|workstation-ui-nx-full)
    export GO2_SENSOR_SOURCE_MODE=external
    ;;
  *)
    echo "unsupported GO2_RUNTIME_PLACEMENT: $GO2_RUNTIME_PLACEMENT" >&2
    return 1
    ;;
esac

[[ "$ROS_DOMAIN_ID" =~ ^[0-9]+$ ]] && (( ROS_DOMAIN_ID <= 232 )) || {
  echo "ROS_DOMAIN_ID must be an integer in 0..232" >&2
  return 1
}
