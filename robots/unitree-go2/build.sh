#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build only. Hardware sessions use the supervised indoor workflow.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
source /opt/ros/humble/setup.bash
source scripts/env.sh
source scripts/unitree.sh
python3 scripts/fetch_model.py

if [[ "$UNITREE_ROS2_SETUP" == "$ROBONIX_DEPLOY_DIR/rbnx-build/unitree_ros2/install/setup.bash" ]]; then
  colcon --log-base rbnx-build/unitree_ros2/log build \
    --base-paths "$UNITREE_ROS2_DIR/cyclonedds_ws/src/unitree" \
    --build-base rbnx-build/unitree_ros2/build \
    --install-base rbnx-build/unitree_ros2/install \
    --packages-select unitree_api unitree_go --merge-install \
    --cmake-args -DBUILD_TESTING=OFF
fi
source "$UNITREE_ROS2_SETUP"
bash primitives/go2_motion_state_relay/scripts/build_ros.sh
case "${1:-}" in
  -f|--file) exec rbnx build "$@" ;;
  *) exec rbnx build -f robonix_manifest.yaml "$@" ;;
esac
