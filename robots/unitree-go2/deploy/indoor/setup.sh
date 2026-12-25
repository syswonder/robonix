#!/usr/bin/env bash
# Source and build only. Never boots services, publishes commands or connects to the robot.
set -eo pipefail
umask 077
source "$(dirname "$0")/runtime.sh"
export ROS_LOCALHOST_ONLY=1 GO2_ALLOW_MOTION=0 GO2_OPERATOR_PRESENT=0 GO2_SAFETY_ACK=""
unset GO2_STAGED_NAV2_RUNTIME_ACK GO2_INDOOR_HOLD_ZERO
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
export CARGO_BUILD_JOBS="${CARGO_BUILD_JOBS:-$CMAKE_BUILD_PARALLEL_LEVEL}"
export UV_PYTHON_DOWNLOADS=never
mkdir -p "$indoor/bin" "$ROBONIX_HOME" "$indoor/logs"
cd "$go2_root"
# Avoid switching service trees beneath a running deployment.
source "$go2_root/scripts/runtime_lease.sh"
go2_runtime_lease_acquire "$go2_root/rbnx-build/run" indoor-build
if [[ -f "$indoor/ready" ]]; then mv "$indoor/ready" "$indoor/previous-build"; fi
source "$go2_root/scripts/unitree.sh"
python3 "$go2_root/scripts/fetch_model.py"
client=()
for opt in "$@"; do
    if [[ "$opt" == --client ]]; then client=(--client); fi
done
echo '[1/5] Preparing isolated source trees'
/usr/bin/python3 "$indoor_dir/stage_sources.py" "$@"
echo '[2/5] Building Robonix CLI, code generator, Atlas and Soma'
(
    cd "$ROBONIX_SOURCE_PATH"
    export CARGO_TARGET_DIR="$indoor/cargo-target" CARGO_INCREMENTAL=0
    bins=(rbnx robonix-codegen robonix-atlas robonix-soma)
    packages=(-p robonix-cli -p robonix-codegen -p robonix-atlas -p robonix-soma)
    if (( ${#client[@]} )); then
        bins+=(robonix-liaison robonix-vitals)
        packages+=(-p robonix-liaison -p robonix-vitals)
    fi
    cargo build --release --locked "${packages[@]}"
    for binary in "${bins[@]}"; do
        ln -sfn "$CARGO_TARGET_DIR/release/$binary" "$indoor/bin/$binary"
    done
    uv venv --python /usr/bin/python3 --system-site-packages --allow-existing "$indoor/python"
    VIRTUAL_ENV="$indoor/python" uv sync --locked --active --package robonix-api --extra codegen --no-managed-python
    rbnx setup "$ROBONIX_SOURCE_PATH"
)
echo '[3/5] Building Unitree messages and corrected state relay'
u="$go2_root/rbnx-build/unitree_ros2"
colcon --log-base "$u/log" build --base-paths "$UNITREE_ROS2_DIR/cyclonedds_ws/src/unitree" \
    --build-base "$u/build" --install-base "$u/install" --packages-select unitree_api unitree_go \
    --merge-install --cmake-args -DBUILD_TESTING=OFF
source "$UNITREE_ROS2_SETUP"
bash primitives/go2_motion_state_relay/scripts/build_ros.sh
echo '[4/5] Building private mapping overlay'
bash "$indoor_dir/build_slam.sh" "$indoor/services"
echo '[5/5] Building the passive Robonix deployment'
if (( ${#client[@]} )); then
    # The desktop UI needs Python >=3.11. Do not load ROS's Python 3.10
    # paths there or install the attention/Whisper stack for streaming ASR.
    (
        cd "$indoor/services/robonix-client"
        unset PYTHONPATH PYTHONHOME
        UV_PROJECT_ENVIRONMENT="$indoor/client" uv sync --frozen --extra audio \
            --python "${GO2_CLIENT_PYTHON:->=3.11}" --no-install-project
        PYTHONPATH="$PWD/src" "$indoor/client/bin/python" -c 'import robonix_client, sounddevice'
    )
    export SPEECH_BACKEND=custom
    speech="$ROBONIX_SOURCE_PATH/services/speech"
    /usr/bin/python3 "$speech/scripts/download_models.py" "$speech/rbnx-build/models" asr
fi
profile="$(python3 "$indoor_dir/profile_go2.py" prebuild "${client[@]}")"
cd "$profile"
rbnx update -y
rbnx build |& tee build.log
if grep -q '  ✗ ' build.log; then exit 1; fi
printf "%s\\n" "$profile" > "$indoor/ready"
echo "Build complete. No robot session started. Run ./go2 doctor"
