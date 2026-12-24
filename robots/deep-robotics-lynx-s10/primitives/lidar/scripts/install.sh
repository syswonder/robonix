#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# lynx_lidar install — prepare the RoboSense Airy driver (rslidar_sdk + rslidar_msg)
# in a colcon workspace, apply the package config and patches, and build it.
#
# Called automatically by scripts/start.sh when the driver binary is missing, so a
# fresh NX (or a wiped workspace) does not need a manual rslidar install. It is
# idempotent: when the binary already exists it does nothing unless FORCE=1.
#
# The driver is not shipped with the package: install.sh downloads the pinned
# upstream commits on demand (shallow, into $RSLIDAR_WS/src) — rslidar_sdk
# v1.5.20, rs_driver v1.5.20 (its submodule, locked explicitly) and rslidar_msg
# v1.5.10. An existing source directory in the workspace is reused.
#
# Env overrides:
#   RSLIDAR_WS            colcon workspace root        (default: ~/rslidar_ws)
#   ROS_SETUP             ROS setup script             (default: /opt/ros/humble/setup.bash)
#   RSLIDAR_SDK_REF       rslidar_sdk commit   (default: v1.5.20 8b4b4b7)
#   RSLIDAR_MSG_REF       rslidar_msg commit   (default: v1.5.10 fe8a95c)
#   RSLIDAR_RS_DRIVER_REF rs_driver commit     (default: v1.5.20 897b14d)
#   RSLIDAR_GIT_MIRROR    URL prefix for GitHub (default: none, fetch github.com
#                         directly; e.g. https://gh-proxy.org/)
#   LIDAR_HOST_IP         host_address in config.yaml  (default: 10.21.33.100)
#   FORCE=1               re-apply config/patches and rebuild even if installed
#   RSLIDAR_KEEP_CONFIG=1 keep the workspace's existing config.yaml untouched
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
WS="${RSLIDAR_WS:-$HOME/rslidar_ws}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
SDK_URL="${RSLIDAR_SDK_URL:-https://github.com/RoboSense-LiDAR/rslidar_sdk.git}"
MSG_URL="${RSLIDAR_MSG_URL:-https://github.com/RoboSense-LiDAR/rslidar_msg.git}"
RS_DRIVER_URL="${RSLIDAR_RS_DRIVER_URL:-https://github.com/RoboSense-LiDAR/rs_driver.git}"
# Locked upstream versions. Keep in sync with README.md.
SDK_REF="${RSLIDAR_SDK_REF:-8b4b4b7ff910799260347821084c59e1c73d50d5}"       # v1.5.20
MSG_REF="${RSLIDAR_MSG_REF:-fe8a95cb242bd294cc3d5e3422f2093fb49a56ee}"       # v1.5.10
RS_DRIVER_REF="${RSLIDAR_RS_DRIVER_REF:-897b14d3bdb6186a75df27ba51b65b5bd5557723}"  # v1.5.20
MIRROR="${RSLIDAR_GIT_MIRROR-}"
HOST_IP="${LIDAR_HOST_IP:-10.21.33.100}"
SDK_DIR="$WS/src/rslidar_sdk"
MSG_DIR="$WS/src/rslidar_msg"
NODE="$WS/install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node"

log() { echo "[lynx_lidar/install] $*"; }
fail() { echo "[lynx_lidar/install] ERROR: $*" >&2; exit 1; }

if [ -x "$NODE" ] && [ "${FORCE:-0}" != "1" ]; then
  log "already installed: $NODE (set FORCE=1 to rebuild)"
  exit 0
fi

[ -f "$ROS_SETUP" ] || fail "ROS setup not found: $ROS_SETUP (set ROS_SETUP or ROS_DISTRO)"
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
set -u

command -v git >/dev/null 2>&1 || fail "git not found"
command -v colcon >/dev/null 2>&1 \
  || fail "colcon not found; install python3-colcon-common-extensions or source the ROS setup"
if ! pkg-config --exists libpcap 2>/dev/null; then
  log "WARNING: libpcap headers not found; build may fail (sudo apt install libpcap-dev)"
fi

mkdir -p "$WS/src"

# GitHub mirrors are tried in order; empty entry means github.com directly.
# GIT_CONFIG_* per command rewrites the https://github.com/ prefix through the
# chosen mirror, so it applies to all three upstream URLs.
MIRRORS=()
[ -n "$MIRROR" ] && MIRRORS+=("$MIRROR")
MIRRORS+=("")

mirror_env() {
  # usage: mirror_env <mirror> git ...
  if [ -n "$1" ]; then
    env GIT_CONFIG_COUNT=1 \
        GIT_CONFIG_KEY_0="url.$1https://github.com/.insteadOf" \
        GIT_CONFIG_VALUE_0="https://github.com/" "${@:2}"
  else
    "${@:2}"
  fi
}

fetch_pinned() {
  # usage: fetch_pinned <url> <dir> <commit> <name>
  # Downloads exactly <commit> into <dir>; returns 1 after trying every mirror.
  local url="$1" dir="$2" ref="$3" name="$4"
  local mirror attempt got
  for mirror in "${MIRRORS[@]}"; do
    for attempt in 1 2 3; do
      log "fetching $name @ ${ref:0:12} (${mirror:-github.com}, attempt $attempt)"
      # Preferred: shallow single-commit fetch. The driver is only needed in
      # the workspace, so skip upstream history.
      rm -rf "$dir"
      mkdir -p "$dir"
      if mirror_env "$mirror" git -C "$dir" init --quiet \
         && mirror_env "$mirror" git -C "$dir" remote add origin "$url" \
         && mirror_env "$mirror" git -C "$dir" fetch --quiet --depth 1 origin "$ref" \
         && git -C "$dir" checkout --quiet FETCH_HEAD; then
        got="$(git -C "$dir" rev-parse HEAD)"
        log "$name at ${got:0:12} (shallow)"
        return 0
      fi
      # Some mirrors reject fetch-by-SHA; fall back to a full clone.
      rm -rf "$dir"
      if mirror_env "$mirror" git clone --quiet "$url" "$dir"; then
        if ! git -C "$dir" checkout --quiet "$ref" 2>/dev/null; then
          git -C "$dir" fetch --quiet origin "$ref" 2>/dev/null || true
        fi
        if git -C "$dir" checkout --quiet "$ref" 2>/dev/null; then
          got="$(git -C "$dir" rev-parse HEAD)"
          log "$name at ${got:0:12}"
          return 0
        fi
        log "commit $ref not found in $name"
      fi
      rm -rf "$dir"   # drop partial checkout before retrying
      sleep 2
    done
  done
  log "WARNING: could not fetch $name @ $ref"
  return 1
}

prepare_source() {
  local dir="$1" url="$2" ref="$3" name="$4"
  if [ -d "$dir" ] && [ -n "$(ls -A "$dir" 2>/dev/null)" ]; then
    log "reusing existing $name source: $dir"
    if [ -d "$dir/.git" ]; then
      log "$name checkout at $(git -C "$dir" rev-parse --short HEAD 2>/dev/null || echo unknown)"
    fi
    return 0
  fi
  rm -rf "$dir"   # empty leftover directory
  fetch_pinned "$url" "$dir" "$ref" "$name" \
    || fail "no source for $name @ $ref"
}

prepare_source "$SDK_DIR" "$SDK_URL" "$SDK_REF" "rslidar_sdk"
prepare_source "$MSG_DIR" "$MSG_URL" "$MSG_REF" "rslidar_msg"

# rs_driver is a submodule of rslidar_sdk. A remote checkout has only an empty
# submodule stub, so fetch the pinned rs_driver commit explicitly (not
# `git submodule update`) — that keeps all three versions locked by the commits
# above regardless of upstream gitlinks.
if [ -f "$SDK_DIR/src/rs_driver/CMakeLists.txt" ]; then
  log "rs_driver source present: $SDK_DIR/src/rs_driver"
else
  rm -rf "$SDK_DIR/src/rs_driver"   # empty submodule stub from checkout
  mkdir -p "$SDK_DIR/src"
  fetch_pinned "$RS_DRIVER_URL" "$SDK_DIR/src/rs_driver" "$RS_DRIVER_REF" "rs_driver" \
    || fail "could not fetch rs_driver @ $RS_DRIVER_REF"
fi

# ── patches ─────────────────────────────────────────────────────────────────
# 1) XYZIRT: per-point timestamps needed by FAST-LIO.
python3 - "$SDK_DIR/CMakeLists.txt" <<'PY'
import pathlib, sys
p = pathlib.Path(sys.argv[1])
s = p.read_text()
if "set(POINT_TYPE XYZIRT)" in s:
    print("[lynx_lidar/install] CMakeLists already XYZIRT")
elif "set(POINT_TYPE XYZI)" in s:
    p.write_text(s.replace("set(POINT_TYPE XYZI)", "set(POINT_TYPE XYZIRT)", 1))
    print("[lynx_lidar/install] CMakeLists: POINT_TYPE XYZI -> XYZIRT")
else:
    sys.exit("[lynx_lidar/install] CMakeLists: unexpected POINT_TYPE line")
PY

# 2) BEST_EFFORT publishers: clouds, IMU and raw packets are all sensor data.
#    A RELIABLE publisher lets Fast DDS flow control throttle the driver thread
#    for every reader as soon as one reader falls behind (measured: IMU
#    196 Hz -> ~5 Hz; a RELIABLE ~1 MB cloud under load grows the queue into
#    GBs and its stamps go seconds stale). Best effort drops samples instead
#    of stalling the driver.
python3 - "$SDK_DIR/src/source/source_pointcloud_ros.hpp" \
          "$SDK_DIR/src/source/source_packet_ros.hpp" <<'PY'
import pathlib, sys

patches = [
    (
        sys.argv[1],
        "cloud_qos.best_effort()",
        "  pub_ = node_ptr_->create_publisher<sensor_msgs::msg::PointCloud2>(ros_send_topic, ros_queue_length);",
        """  {
    // Point clouds are sensor data: BEST_EFFORT lets a slow consumer drop
    // frames instead of blocking this thread via DDS flow control.
    rclcpp::QoS cloud_qos{rclcpp::KeepLast(ros_queue_length)};
    cloud_qos.best_effort();
    pub_ = node_ptr_->create_publisher<sensor_msgs::msg::PointCloud2>(
        ros_send_topic, cloud_qos);
  }""",
        "point-cloud publisher",
    ),
    (
        sys.argv[1],
        "imu_qos.best_effort()",
        "  imu_pub_ = node_ptr_->create_publisher<sensor_msgs::msg::Imu>(ros_send_imu_data_topic, 1000);",
        """  {
    // IMU is sensor data too: a RELIABLE 196 Hz writer is throttled to the
    // slowest reader's callback rate, starving FAST-LIO and rtabmap.
    rclcpp::QoS imu_qos{rclcpp::KeepLast(1000)};
    imu_qos.best_effort();
    imu_pub_ = node_ptr_->create_publisher<sensor_msgs::msg::Imu>(
        ros_send_imu_data_topic, imu_qos);
  }""",
        "IMU publisher",
    ),
    (
        sys.argv[2],
        "packet_qos.best_effort()",
        "  pkt_pub_ = node_ptr_->create_publisher<rslidar_msg::msg::RslidarPacket>(ros_send_topic, ros_queue_length);",
        """  {
    // Raw packets are sensor data as well; best effort for the same
    // flow-control reason (unused unless send_packet_ros is enabled).
    rclcpp::QoS packet_qos{rclcpp::KeepLast(ros_queue_length)};
    packet_qos.best_effort();
    pkt_pub_ = node_ptr_->create_publisher<rslidar_msg::msg::RslidarPacket>(
        ros_send_topic, packet_qos);
  }""",
        "packet publisher",
    ),
]

for path, marker, old, new, label in patches:
    p = pathlib.Path(path)
    s = p.read_text()
    if marker in s:
        print(f"[lynx_lidar/install] {label} already BEST_EFFORT")
        continue
    if old not in s:
        sys.exit(f"[lynx_lidar/install] {label}: unexpected publisher line in {path}")
    p.write_text(s.replace(old, new, 1))
    print(f"[lynx_lidar/install] {label} -> BEST_EFFORT")
PY

# ── deployment config ───────────────────────────────────────────────────────
if [ "${RSLIDAR_KEEP_CONFIG:-0}" != "1" ]; then
  python3 - "$PKG/config/rslidar_config.yaml" "$SDK_DIR/config/config.yaml" "$HOST_IP" <<'PY'
import pathlib, sys
src, dst, host_ip = sys.argv[1:4]
text = pathlib.Path(src).read_text().replace("__LIDAR_HOST_IP__", host_ip)
pathlib.Path(dst).write_text(text)
print(f"[lynx_lidar/install] config.yaml written (host_address={host_ip})")
PY
else
  log "keeping existing config.yaml (RSLIDAR_KEEP_CONFIG=1)"
fi

# ── build ───────────────────────────────────────────────────────────────────
log "building rslidar_msg + rslidar_sdk (ENABLE_IMU_DATA_PARSE=ON)"
BUILD_LOG="$WS/install.log"
if ! ( cd "$WS" && colcon build --packages-select rslidar_msg rslidar_sdk \
         --cmake-args -DENABLE_IMU_DATA_PARSE=ON ) >"$BUILD_LOG" 2>&1; then
  echo "[lynx_lidar/install] build failed; tail of $BUILD_LOG:" >&2
  tail -40 "$BUILD_LOG" >&2
  exit 1
fi

[ -x "$NODE" ] || fail "build finished but $NODE is missing"
log "installed: $NODE"
log "log: $BUILD_LOG"
