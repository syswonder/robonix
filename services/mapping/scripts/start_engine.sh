#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# In-container SLAM engine launcher. Picks the algo from MAPPING_ALGO
# (set by atlas_bridge after parsing config) and execs the
# corresponding ros2 launch.
#
# Supported algos:
#   rtabmap   — Sensor-agnostic graph SLAM. Subscribes to whatever
#               sensors.* the deploy enabled (lidar2d / lidar3d / rgb /
#               depth / odom). Webots tiago = lidar2d + rgb + depth; real
#               robot (mid360) = lidar3d + rgb + depth.
#   slam_toolbox — Karto scan matching + pose graph, 2D lidar only.
#               CPU-only, no database, no visual loop closure.
#   dlio      — Direct LiDAR-Inertial Odometry (3D Livox; real robot)
#   fastlio2  — [BROKEN: drift] kept for repro/debug only
#
# Pre-conditions: atlas_bridge has already written
# /tmp/<algo>_resolved.yaml with discovered topic names.
set -eo pipefail

# Package scripts dir: /mapping/scripts in the container, <pkg>/scripts in
# native mode. Both paths contain the build-time autotrim library.
ENGINE_DIR="$(cd "$(dirname "$0")" && pwd)"

ALGO="${MAPPING_ALGO:-rtabmap}"
RESOLVED="${MAPPING_RESOLVED_DIR:-/tmp}/${ALGO}_resolved.yaml"
ENGINE_PID_FILE="${MAPPING_ENGINE_PID_FILE:-/tmp/mapping_engine_pid}"

source /opt/ros/humble/setup.bash

read_y() {
    # Never fail under `set -e`: grep returns 1 on no match, which
    # would otherwise abort the script before we even get to the
    # case branch. Default-empty is what every caller wants anyway.
    { grep -E "^$1:" "$RESOLVED" 2>/dev/null || true; } | head -1 | awk '{print $2}' || true
}

process_group_alive() {
    local pgid="$1"
    ps -eo pgid= | awk -v wanted="$pgid" '$1 == wanted { found=1 } END { exit !found }'
}

stop_process_group() {
    local pgid="${1:-}"
    [[ "$pgid" =~ ^[0-9]+$ ]] || return 0
    process_group_alive "$pgid" || return 0
    kill -TERM -- "-$pgid" 2>/dev/null || true
    for _ in $(seq 1 25); do
        process_group_alive "$pgid" || return 0
        sleep 0.2
    done
    kill -KILL -- "-$pgid" 2>/dev/null || true
}

clear_engine_pid_file() {
    local expected="${1:-}" recorded=""
    recorded="$(cat "$ENGINE_PID_FILE" 2>/dev/null || true)"
    if [[ -z "$expected" || "$recorded" == "$expected" ]]; then
        rm -f "$ENGINE_PID_FILE"
    fi
}

# Where the engine publishes the map cloud: the topic Atlas registered.
MAP_CLOUD_TOPIC=$(read_y map_cloud_topic)
MAP_CLOUD_TOPIC="${MAP_CLOUD_TOPIC:-/robonix/map/cloud}"

case "$ALGO" in
    rtabmap)
        # Sensor inputs are deploy-driven. Every topic comes from
        # /tmp/<algo>_resolved.yaml, written by atlas_bridge after it
        # resolved the contracts enabled by `sensors.*` in the deploy
        # manifest. Keys (see atlas_bridge:_SENSOR_CONTRACTS):
        #   scan_topic       ← robonix/primitive/lidar/lidar    (lidar2d)
        #   lidar_topic      ← robonix/primitive/lidar/lidar3d  (lidar3d)
        #   odom_topic       ← robonix/primitive/chassis/odom
        #   rgb_topic        ← robonix/primitive/camera/rgb
        #   depth_topic      ← robonix/primitive/camera/depth
        # Webots tiago = lidar2d + rgb + depth + odom.
        # Real robot   = lidar3d + rgb + depth + odom (+ imu, which rtabmap uses
        #                for ICP odometry when no odom provider is bound).
        # Anything not present in resolved.yaml passes through as the
        # `<none>` sentinel and the launch file disables that subscription.
        SCAN_TOPIC=$(read_y scan_topic)
        SCAN_CLOUD_TOPIC=$(read_y lidar_topic)
        ODOM_TOPIC=$(read_y odom_topic)
        RGB_TOPIC=$(read_y rgb_topic)
        DEPTH_TOPIC=$(read_y depth_topic)
        IMU_TOPIC=$(read_y imu_topic)
        DESKEW_LIDAR=$(read_y deskew_lidar)
        SCAN_TOPIC="${SCAN_TOPIC:-<none>}"
        SCAN_CLOUD_TOPIC="${SCAN_CLOUD_TOPIC:-<none>}"
        ODOM_TOPIC="${ODOM_TOPIC:-<none>}"
        RGB_TOPIC="${RGB_TOPIC:-<none>}"
        DEPTH_TOPIC="${DEPTH_TOPIC:-<none>}"
        IMU_TOPIC="${IMU_TOPIC:-<none>}"
        DESKEW_LIDAR="${DESKEW_LIDAR:-false}"
        # tf + time-source from atlas_bridge's resolved.yaml (cfg-driven
        # in the deploy manifest); fall back to legacy env / defaults.
        # Real-robot bring-ups without a chassis TF override base_frame
        # to the lidar's own frame so rtabmap doesn't block on base_link.
        BASE_FRAME=$(read_y base_frame)
        ODOM_FRAME=$(read_y odom_frame)
        NAV_ODOM_BRIDGE=$(read_y navigation_odom_bridge)
        NAV_ODOM_TOPIC=$(read_y navigation_odom_topic)
        NAV_ODOM_FRAME=$(read_y navigation_odom_frame)
        USE_SIM_TIME_R=$(read_y use_sim_time)
        BASE_FRAME="${BASE_FRAME:-base_link}"
        ODOM_FRAME="${ODOM_FRAME:-odom}"
        NAV_ODOM_BRIDGE="${NAV_ODOM_BRIDGE:-false}"
        NAV_ODOM_TOPIC="${NAV_ODOM_TOPIC:-/odom}"
        NAV_ODOM_FRAME="${NAV_ODOM_FRAME:-odom}"
        USE_SIM_TIME="${USE_SIM_TIME_R:-${MAPPING_USE_SIM_TIME:-true}}"
        # The RTAB-Map UI is the default view of a mapping session. It needs
        # an X server, so fall back to headless when the container has none
        # rather than letting the launch die.
        ENABLE_VIZ="${MAPPING_ENABLE_VIZ:-true}"
        if [ "$ENABLE_VIZ" = "true" ] && [ -z "${DISPLAY:-}" ]; then
            echo "[mapping] no DISPLAY; starting rtabmap without its UI" >&2
            ENABLE_VIZ=false
        fi
        # Map persistence (atlas_bridge wrote these from the deploy's
        # map_id / map_mode config). Empty database_path = ephemeral.
        DATABASE_PATH=$(read_y database_path)
        MAP_MODE=$(read_y map_mode)
        RESET_MAP=$(read_y reset_map)
        RTABMAP_OVERRIDES_FILE=$(read_y rtabmap_overrides_file)
        MAP_MODE="${MAP_MODE:-mapping}"
        RESET_MAP="${RESET_MAP:-false}"
        echo "[start_engine] rtabmap persistence: db=${DATABASE_PATH:-<ephemeral>} mode=$MAP_MODE reset=$RESET_MAP"
        # Only pass database_path when it is set. ros2 launch rejects an
        # empty `database_path:=` ("malformed launch argument"), so the
        # ephemeral case (no map_id) must omit the argument entirely and
        # let the launch file's default ("" → temp db) take over.
        DB_ARG=()
        [ -n "$DATABASE_PATH" ] && DB_ARG=(database_path:="$DATABASE_PATH")
        OVERRIDES_ARG=()
        [ -n "$RTABMAP_OVERRIDES_FILE" ] && OVERRIDES_ARG=(rtabmap_overrides_file:="$RTABMAP_OVERRIDES_FILE")
        echo "[start_engine] rtabmap scan2d=$SCAN_TOPIC scan3d=$SCAN_CLOUD_TOPIC odom=$ODOM_TOPIC rgb=$RGB_TOPIC depth=$DEPTH_TOPIC imu=$IMU_TOPIC deskew=$DESKEW_LIDAR base=$BASE_FRAME odomf=$ODOM_FRAME use_sim_time=$USE_SIM_TIME viz=$ENABLE_VIZ"
        # Bounded Working Memory moves old signatures to SQLite, but glibc
        # keeps the freed pages in its arenas, so RSS/PSS still climbs with
        # node count. Preload a tiny library that calls malloc_trim(0) inside
        # the rtabmap process; its constructor only arms when comm==rtabmap,
        # so ros2 launch/python children are unaffected. scripts/build.sh
        # compiles it for the target during the package build.
        AUTOTRIM_LIB="${MAPPING_AUTOTRIM_LIB:-$ENGINE_DIR/libmapping_autotrim.so}"
        if [ "${MAPPING_AUTOTRIM:-true}" = "true" ] && [ -f "$AUTOTRIM_LIB" ]; then
            export LD_PRELOAD="$AUTOTRIM_LIB${LD_PRELOAD:+:$LD_PRELOAD}"
            export AUTOTRIM_ONLY=component_conta
            export AUTOTRIM_INTERVAL_S="${MAPPING_AUTOTRIM_INTERVAL_S:-30}"
            echo "[start_engine] autotrim: $AUTOTRIM_LIB every ${AUTOTRIM_INTERVAL_S}s"
        fi
        # Run launch in the background so a sidecar can scrape
        # rtabmap_slam's actual --params-file path (the temp file ros2
        # launch generated, e.g. /tmp/launch_params_xxxxxx) plus its
        # contents and log them into mapping.log. Without this the only
        # way to find that file is `ps -ef | grep rtabmap`, which is
        # hostile to debugging parameter resolution.
        ros2 launch "${MAPPING_LAUNCH_DIR:-/mapping/launch}/rtabmap_2d.launch.py" \
            scan_topic:="$SCAN_TOPIC" \
            scan_cloud_topic:="$SCAN_CLOUD_TOPIC" \
            odom_topic:="$ODOM_TOPIC" \
            rgb_topic:="$RGB_TOPIC" \
            depth_topic:="$DEPTH_TOPIC" \
            imu_topic:="$IMU_TOPIC" \
            map_cloud_topic:="$MAP_CLOUD_TOPIC" \
            deskew_lidar:="$DESKEW_LIDAR" \
            base_frame:="$BASE_FRAME" \
            odom_frame:="$ODOM_FRAME" \
            navigation_odom_bridge:="$NAV_ODOM_BRIDGE" \
            navigation_odom_topic:="$NAV_ODOM_TOPIC" \
            navigation_odom_frame:="$NAV_ODOM_FRAME" \
            use_sim_time:="$USE_SIM_TIME" \
            enable_viz:="$ENABLE_VIZ" \
            map_mode:="$MAP_MODE" \
            reset_map:="$RESET_MAP" \
            "${OVERRIDES_ARG[@]}" \
            "${DB_ARG[@]}" &
        LAUNCH_PID=$!
        (
            python3 - <<'PYEOF'
import time, subprocess
deadline = time.time() + 10
seen = set()
while time.time() < deadline:
    try:
        out = subprocess.check_output(["pgrep", "-af", "component_container"], text=True)
    except subprocess.CalledProcessError:
        time.sleep(0.4); continue
    for ln in out.splitlines():
        if not ln:
            continue
        pid = ln.split()[0]
        if pid in seen:
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                argv = f.read().split(b"\x00")
        except FileNotFoundError:
            continue
        seen.add(pid)
        params = None
        for i, a in enumerate(argv):
            if a == b"--params-file" and i + 1 < len(argv):
                params = argv[i + 1].decode("utf-8", "replace")
                break
        if params:
            print(f"[start_engine] >>> component_container pid={pid} params-file={params}", flush=True)
            print(f"[start_engine] >>> ----- begin {params} -----", flush=True)
            try:
                with open(params) as f:
                    for line in f.read().splitlines():
                        print(f"[start_engine]    {line}", flush=True)
            except OSError as e:
                print(f"[start_engine] >>> ERR reading {params}: {e}", flush=True)
            print(f"[start_engine] >>> ----- end {params} -----", flush=True)
        else:
            print(f"[start_engine] >>> component_container pid={pid} has no --params-file in argv", flush=True)
    if seen:
        break
    time.sleep(0.4)
else:
    print("[start_engine] >>> WARN: no component_container process found within 10s", flush=True)
PYEOF
        ) &
        wait $LAUNCH_PID
        ;;

    slam_toolbox)
        # Karto scan matching + pose graph, 2D lidar only. Needs scan_topic;
        # everything else has a default. Frames come from the deploy config the
        # same way rtabmap gets them.
        SCAN_TOPIC=$(read_y scan_topic)
        BASE_FRAME=$(read_y base_frame); ODOM_FRAME=$(read_y odom_frame)
        MAP_MODE=$(read_y map_mode); USE_SIM_TIME=$(read_y use_sim_time)
        # Scan-matching knobs: absent from the contract means "use the launch
        # default", which is sized for a slow indoor platform.
        ST_TRAVEL=$(read_y slam_toolbox_min_travel_m)
        ST_HEADING=$(read_y slam_toolbox_min_heading_rad)
        ST_BUFFER=$(read_y slam_toolbox_scan_buffer)
        ST_LOOP=$(read_y slam_toolbox_loop_search_m)
        ST_MAX_RANGE=$(read_y slam_toolbox_max_laser_range_m)
        ST_LOOP_SPACE=$(read_y slam_toolbox_loop_search_space_m)
        ST_LOOP_COARSE=$(read_y slam_toolbox_loop_response_coarse)
        ST_LOOP_FINE=$(read_y slam_toolbox_loop_response_fine)
        ST_LOOP_VAR=$(read_y slam_toolbox_loop_max_variance_coarse)
        ST_DIST_PENALTY=$(read_y slam_toolbox_min_distance_penalty)
        ST_EXPAND=$(read_y slam_toolbox_use_response_expansion)
        ST_LOSS=$(read_y slam_toolbox_ceres_loss_function)
        HEIGHT_GUARD=$(read_y scan_height_guard_enabled)
        HEIGHT_GUARD="${HEIGHT_GUARD:-false}"
        case "$HEIGHT_GUARD" in true|false) ;; *) echo "[start_engine] ERR: invalid scan_height_guard_enabled" >&2; exit 2 ;; esac
        ST_ARGS=""
        [ -n "$ST_TRAVEL" ] && [ "$ST_TRAVEL" != "<none>" ] && ST_ARGS="$ST_ARGS minimum_travel_distance:=$ST_TRAVEL"
        [ -n "$ST_HEADING" ] && [ "$ST_HEADING" != "<none>" ] && ST_ARGS="$ST_ARGS minimum_travel_heading:=$ST_HEADING"
        [ -n "$ST_BUFFER" ] && [ "$ST_BUFFER" != "<none>" ] && ST_ARGS="$ST_ARGS scan_buffer_size:=$ST_BUFFER"
        [ -n "$ST_LOOP" ] && [ "$ST_LOOP" != "<none>" ] && ST_ARGS="$ST_ARGS loop_search_maximum_distance:=$ST_LOOP"
        [ -n "$ST_MAX_RANGE" ] && [ "$ST_MAX_RANGE" != "<none>" ] && ST_ARGS="$ST_ARGS max_laser_range:=$ST_MAX_RANGE"
        [ -n "$ST_LOOP_SPACE" ] && [ "$ST_LOOP_SPACE" != "<none>" ] && ST_ARGS="$ST_ARGS loop_search_space_dimension:=$ST_LOOP_SPACE"
        [ -n "$ST_LOOP_COARSE" ] && [ "$ST_LOOP_COARSE" != "<none>" ] && ST_ARGS="$ST_ARGS loop_match_minimum_response_coarse:=$ST_LOOP_COARSE"
        [ -n "$ST_LOOP_FINE" ] && [ "$ST_LOOP_FINE" != "<none>" ] && ST_ARGS="$ST_ARGS loop_match_minimum_response_fine:=$ST_LOOP_FINE"
        [ -n "$ST_LOOP_VAR" ] && [ "$ST_LOOP_VAR" != "<none>" ] && ST_ARGS="$ST_ARGS loop_match_maximum_variance_coarse:=$ST_LOOP_VAR"
        [ -n "$ST_DIST_PENALTY" ] && [ "$ST_DIST_PENALTY" != "<none>" ] && ST_ARGS="$ST_ARGS minimum_distance_penalty:=$ST_DIST_PENALTY"
        [ -n "$ST_EXPAND" ] && [ "$ST_EXPAND" != "<none>" ] && ST_ARGS="$ST_ARGS use_response_expansion:=$ST_EXPAND"
        [ -n "$ST_LOSS" ] && [ "$ST_LOSS" != "<none>" ] && ST_ARGS="$ST_ARGS ceres_loss_function:=$ST_LOSS"
        if [ -z "$SCAN_TOPIC" ] || [ "$SCAN_TOPIC" = "<none>" ]; then
            echo "[start_engine] ERR: slam_toolbox needs a 2D lidar (scan_topic); none resolved" >&2
            exit 2
        fi
        echo "[start_engine] slam_toolbox scan=$SCAN_TOPIC base=${BASE_FRAME:-base_link} odom=${ODOM_FRAME:-odom} mode=${MAP_MODE:-mapping}"
        # Which slam_toolbox executable runs is fixed when the process starts:
        # the asynchronous node maps and never stops mapping, and localizing on
        # a saved map without editing it is a different executable. So the
        # engine is supervised here rather than exec'd. `load_map` asks for the
        # swap by writing the request file and stopping the launch; this loop
        # starts the other one. The entrypoint waits on THIS script, so the
        # container survives a swap -- killing the launch directly used to end
        # the container with it.
        # `setsid` below is load-bearing. ros2 launch signals its own process
        # group when it shuts down, and with the launch in this script's group
        # that reached the entrypoint too: stopping the engine to swap it took
        # the whole container down with exit 143.
        ENGINE_REQUEST=/tmp/mapping_engine_request
        ENGINE_ARGS=/tmp/mapping_engine_args
        OLD_ENGINE_PID="$(cat "$ENGINE_PID_FILE" 2>/dev/null || true)"
        if [[ "$OLD_ENGINE_PID" =~ ^[0-9]+$ ]] && process_group_alive "$OLD_ENGINE_PID"; then
            echo "[start_engine] ERR: stale slam_toolbox process group $OLD_ENGINE_PID is still alive; run the mapping stop hook before restarting" >&2
            exit 3
        fi
        clear_engine_pid_file
        # A localization deployment must not briefly launch a fresh mapping
        # node. atlas_bridge will run load_map's staged handover: saved grid +
        # global localizer first, localization_slam_toolbox_node only after a
        # pose is accepted. Starting idle also guarantees one map->odom owner.
        if [ "${MAP_MODE:-mapping}" = "localization" ]; then
            printf '%s\n' idle > "$ENGINE_REQUEST"
        else
            : > "$ENGINE_REQUEST"
        fi
        LAUNCH_PID=""
        cleanup_slam_toolbox() {
            stop_process_group "$LAUNCH_PID"
            clear_engine_pid_file "$LAUNCH_PID"
            rm -f "$ENGINE_REQUEST" "$ENGINE_ARGS"
        }
        trap 'cleanup_slam_toolbox; exit 143' TERM INT
        trap cleanup_slam_toolbox EXIT
        while true; do
            REQ=$(cat "$ENGINE_REQUEST" 2>/dev/null || true)
            if [ "$REQ" = "idle" ]; then
                # Deliberately nothing running: between a load and a confirmed
                # relocalization no one should be publishing map -> odom, so a
                # consumer cannot act on a pose nothing has checked.
                sleep 1
                continue
            fi
            if [ "$REQ" = "localization" ] && [ -s "$ENGINE_ARGS" ]; then
                echo "[start_engine] slam_toolbox -> localization node"
                # shellcheck disable=SC2046  # the args file is one arg per line
                # The deployment's scan-matching overrides apply to both nodes.
                setsid ros2 launch "${MAPPING_LAUNCH_DIR:-/mapping/launch}/slam_toolbox_localization.launch.py" \
                    $(cat "$ENGINE_ARGS") map_cloud_topic:="$MAP_CLOUD_TOPIC" $ST_ARGS &
            else
                echo "[start_engine] slam_toolbox -> mapping node"
                RESUME_ARGS=()
                if [ "$REQ" = "mapping" ] && [ -s "$ENGINE_ARGS" ]; then
                    mapfile -t RESUME_ARGS < "$ENGINE_ARGS"
                fi
                setsid ros2 launch "${MAPPING_LAUNCH_DIR:-/mapping/launch}/slam_toolbox_2d.launch.py" \
                    scan_topic:="$SCAN_TOPIC" \
                    map_cloud_topic:="$MAP_CLOUD_TOPIC" \
                    scan_height_guard_enabled:="$HEIGHT_GUARD" \
                    base_frame:="${BASE_FRAME:-base_link}" \
                    odom_frame:="${ODOM_FRAME:-odom}" \
                    map_mode:="mapping" \
                    use_sim_time:="${USE_SIM_TIME:-false}" \
                    $ST_ARGS "${RESUME_ARGS[@]}" &
            fi
            LAUNCH_PID=$!
            echo "$LAUNCH_PID" > "$ENGINE_PID_FILE"
            # `|| true` matters: this script runs under `set -e`, the engine is
            # stopped with SIGTERM whenever the mode is swapped, and an errexit
            # on a 143 from `wait` ended the script -- which closed the pipe the
            # entrypoint waits on and took the whole container down with it.
            wait "$LAUNCH_PID" || true
            clear_engine_pid_file "$LAUNCH_PID"
            LAUNCH_PID=""
            echo "[start_engine] slam_toolbox launch exited; restarting in 2s"
            sleep 2
        done
        ;;
    dlio)
        # Direct LiDAR-Inertial Odometry — real-robot 3D livox path.
        # Requires the `dlio` ros2 package mounted/installed in the
        # image; for desktop deploys bind-mount the slam_alt_ws colcon
        # build at /ws/install.
        if [ -f /ws/install/setup.bash ]; then
            source /ws/install/setup.bash
        else
            echo "[start_engine] ERR: dlio needs /ws/install (slam_alt_ws colcon build)" >&2
            exit 2
        fi
        echo "[start_engine] dlio (3D Livox + IMU)"
        exec ros2 launch dlio dlio.launch.py
        ;;

    fastlio2)
        # [BROKEN: drift] kept only so the repro path stays reachable.
        # Image must include /ws/install built from FASTLIO2_ROS2
        # (the heavier Dockerfile.fastlio2_full path). Do NOT pick
        # fastlio2 for any production deploy until the global drift
        # issue is fixed.
        if [ -f /ws/install/setup.bash ]; then
            source /ws/install/setup.bash
        fi
        echo "[start_engine] WARN fastlio2 has known drift; use for repro only"
        exec ros2 launch "${MAPPING_LAUNCH_DIR:-/mapping/launch}/slam_mapping_native.launch.py"
        ;;

    *)
        echo "[start_engine] unknown algo: $ALGO (supported: rtabmap | slam_toolbox | dlio | fastlio2)" >&2
        exit 2
        ;;
esac
