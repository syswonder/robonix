#!/usr/bin/env bash
# Read-only host inventory. No DDS discovery, network or robot access.
set -eo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
indoor="${GO2_INDOOR_HOME:-$HOME/.local/share/robonix/go2-indoor}"
missing=0
missing_item() {
    printf '  missing  %s\n' "$1"
    missing=1
}
client=0
case "${1:-}" in
    --client) client=1 ;;
    "") ;;
    *) echo "Usage: ./go2 doctor [--client]" >&2; exit 2 ;;
esac
echo 'Build prerequisites'
for cmd in git tar cmake g++ pkg-config protoc colcon cargo rustc uv bwrap flock; do
    command -v "$cmd" >/dev/null || missing_item "$cmd"
done
/usr/bin/python3 -c 'import yaml,numpy,PIL' 2>/dev/null || missing_item 'python3-yaml python3-numpy python3-pil'
for header in ceres/ceres.h suitesparse/cholmod.h boost/serialization/serialization.hpp openssl/ssl.h; do
    [[ -r "/usr/include/$header" || -r "/usr/local/include/$header" ]] || missing_item "$header"
done
if [[ -r /opt/ros/humble/setup.bash ]]; then
    source /opt/ros/humble/setup.bash
    for pkg in rclpy robot_state_publisher rviz_common rmw_cyclonedds_cpp slam_toolbox nav2_bringup nav2_regulated_pure_pursuit_controller \
               rtabmap_slam rtabmap_util imu_filter_madgwick pointcloud_to_laserscan; do
        ros2 pkg prefix "$pkg" >/dev/null 2>&1 || missing_item "ROS Humble $pkg"
    done
    if prefix="$(ros2 pkg prefix slam_toolbox 2>/dev/null)"; then
        # The pinned map service uses an exact Karto graph ABI.
        grep -q '<version>2.6.10</version>' "$prefix/share/slam_toolbox/package.xml" ||
            missing_item 'slam_toolbox 2.6.10 (required for graph tools)'
    fi
else
    missing_item 'ROS 2 Humble (/opt/ros/humble/setup.bash)'
fi
if (( client )); then
    if command -v uv >/dev/null; then
        if client_python="$(uv python find --no-project --offline --no-python-downloads "${GO2_CLIENT_PYTHON:->=3.11}" 2>/dev/null)" &&
            "$client_python" -c 'import sys; sys.exit(sys.version_info < (3, 11))'; then
            echo "  Client Python · $client_python"
        else
            missing_item 'Python >= 3.11 for Client (set GO2_CLIENT_PYTHON to the executable)'
        fi
    fi
    /usr/bin/python3 -c 'from ctypes import CDLL; CDLL("libportaudio.so.2")' 2>/dev/null ||
        missing_item 'libportaudio2 for desktop voice'
fi
if (( missing == 0 )); then echo '  OK · basic tools and ROS packages'; fi
for cmd in ip tcpdump pkexec; do
    command -v "$cmd" >/dev/null || echo "  hardware calibration requires $cmd"
done
echo 'Indoor deployment'
echo "  $indoor"
if [[ -f "$indoor/ready" ]]; then
    for file in bin/{rbnx,robonix-atlas,robonix-soma,robonix-codegen} python/bin/python3 \
        services/robonix/services/navigation/rbnx-build/codegen/proto_gen/navigation_pb2.py \
        services/robonix/services/mapping/rbnx-build/go2-turn/lib/{libtoolbox_common,libkartoSlamToolbox}.so \
        services/robonix/robots/unitree-go2/primitives/go2_chassis/rbnx-build/sdk/install/bin/go2_sport_daemon; do
        [[ -f "$indoor/$file" ]] || missing_item "$file"
    done
    [[ -r "$root/rbnx-build/unitree_ros2/install/setup.bash" ]] || missing_item 'Unitree messages'
    [[ -x "$root/primitives/go2_motion_state_relay/.build/ros/install/go2_motion_state_relay/lib/go2_motion_state_relay/workstation_motion_state_relay" ]] || missing_item 'motion state relay'
    if (( client )); then
        if [[ ! -x "$indoor/bin/robonix-vitals" ]]; then
            echo '  Client health streams unavailable · run ./go2 setup --client to add them'
        fi
        for file in bin/robonix-liaison client/bin/python \
            services/robonix-client/src/robonix_client/static/index.html \
            services/robonix/primitives/audio/client_bridge/rbnx-build/venv/bin/python \
            services/robonix/services/speech/rbnx-build/venv/bin/python \
            services/robonix/services/speech/rbnx-build/models/sherpa-onnx-streaming-paraformer-bilingual-zh-en/.verified.json; do
            [[ -f "$indoor/$file" ]] || missing_item "$file (run ./go2 setup --client)"
        done
        grep -q 'NavigateThroughPoses' "$indoor/services/robonix/services/navigation/rbnx-build/codegen/proto_gen/navigation_pb2.py" 2>/dev/null ||
            missing_item 'continuous navigation bindings (re-run setup)'
    fi
    if (( missing == 0 )); then echo '  OK · build artifacts present'; fi
else
    echo '  not built here yet · run ./go2 setup'
fi
echo 'No robot or active services checked.'
exit "$missing"
