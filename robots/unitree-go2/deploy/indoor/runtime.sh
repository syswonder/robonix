# Sourced only in the indoor command's subprocess. No edits to the user's ROS setup.
indoor_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
go2_root="$(cd "$indoor_dir/../.." && pwd)"
export GO2_INDOOR_HOME="${GO2_INDOOR_HOME:-$HOME/.local/share/robonix/go2-indoor}"
mkdir -p "$GO2_INDOOR_HOME"
GO2_INDOOR_HOME="$(cd "$GO2_INDOOR_HOME" && pwd -P)"
indoor="$GO2_INDOOR_HOME"
export ROBONIX_SOURCE_PATH="$indoor/services/robonix"
export ROBONIX_DEPLOY_DIR="$go2_root" ROBONIX_HOME="$indoor/robonix-home"
export UNITREE_ROS2_SETUP="$go2_root/rbnx-build/unitree_ros2/install/setup.bash"
export RBNX_RUNTIME_PYTHON="$indoor/python/bin/python3" MAPPING_NATIVE_PYTHON="$indoor/python/bin/python3"
export RBNX_CODEGEN_PYTHON="$indoor/python/bin/python3" ROBONIX_GATEWAY_PYTHON=/usr/bin/python3
export ROBONIX_ATLAS=127.0.0.1:50051 ROBONIX_PROVIDER_BIND_HOST=127.0.0.1 ROBONIX_ADVERTISE_HOST=127.0.0.1
export ROBONIX_MAPPING_FORCE=native ROBONIX_NAV2_FORCE=native
export MAPPING_WEBUI_HOST=127.0.0.1 MAPPING_WEBUI_PORT=8091 MAPPING_SCAN_TOPIC=/scanner/scan
export MAPPING_LASER_OFFSET_XY="0 0" MAPPING_RESOLVED_DIR=/tmp
export MAPPING_MAPS_DIR="$indoor/state/maps" MAPPING_CHECKPOINT_DIR="$indoor/state/checkpoints"
export MAPPING_RUNTIME_DB_DIR="$indoor/state/runtime-db" GO2_ORIGINAL_ROOT="$go2_root"
export PYTHONUNBUFFERED=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export PATH="$indoor/bin:$indoor/python/bin:$PATH"
export NO_PROXY="127.0.0.1,localhost,${NO_PROXY:-}" no_proxy="127.0.0.1,localhost,${no_proxy:-}"
unset VIRTUAL_ENV UV_PROJECT_ENVIRONMENT
source /opt/ros/humble/setup.bash

go2_indoor_link() {
    local dev="${GO2_NETWORK_INTERFACE:?export GO2_NETWORK_INTERFACE with the dedicated robot NIC}"
    [[ "$dev" =~ ^[a-zA-Z0-9_.:-]+$ && -d "/sys/class/net/$dev" ]] || {
        echo "Go2 interface not found: $dev" >&2
        return 2
    }
    source "$UNITREE_ROS2_SETUP"
    export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 GO2_SENSOR_SOURCE_MODE=local
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$dev\"/></Interfaces><AllowMulticast>true</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>"
    unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE ROS_STATIC_PEERS
}
