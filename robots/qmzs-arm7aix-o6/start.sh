#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Start this robot deployment: load .env -> ROS 2 environment -> device preflight
# -> start Zenoh router -> rbnx boot.
#
# Device exclusivity (each item can be held by only one process):
#   - arm7aix_controller: U2CAN serial port, default /dev/ttyACM0 (ARM7AIX_SERIAL_PORT overrides)
#   - o6_hand: CAN interface, default can2 (LINKERHAND_CAN_IFACE overrides)
#   - orbbec_camera: Orbbec camera (if libuvc cannot open it, it keeps retrying)
# The handeye-calibration web page on the same host occupies the serial port and
# camera and makes boot fail; stop it first.
# Set SKIP_DEVICE_PREFLIGHT=1 to skip the serial/camera occupancy checks when safe.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"

# Local private config (VLM credentials, etc.); rbnx boot expands ${VLM_*} from
# the environment.
if [[ -f "$ROOT/.env" ]]; then set -a; source "$ROOT/.env"; set +a; fi
source "$ROOT/ros2_env.sh"

manifest="${ROBONIX_MANIFEST:-$ROOT/robonix_manifest.yaml}"
if [[ "$manifest" != /* ]]; then manifest="$ROOT/$manifest"; fi
if [[ ! -f "$manifest" ]]; then echo "Robonix manifest not found: $manifest" >&2; exit 1; fi
export ROBONIX_MANIFEST="$manifest"
if [[ ! -x "$RBNX_PYTHON" ]]; then echo "Python environment missing; run ./setup.sh first" >&2; exit 1; fi
if ! command -v rbnx >/dev/null 2>&1; then echo "rbnx not found; check PATH." >&2; exit 1; fi

# -- Serial port preflight ----------------------------------------------------
device="${ARM7AIX_SERIAL_PORT:-/dev/ttyACM0}"
if [[ ! -c "$device" ]]; then
  echo "U2CAN serial port not found: $device" >&2
  ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true
  echo "Make sure the adapter is plugged in; if the device name differs, run ARM7AIX_SERIAL_PORT=/dev/ttyACM1 ./start.sh." >&2
  exit 1
fi
if [[ ! -r "$device" || ! -w "$device" ]]; then
  echo "Current user cannot read/write the serial port: $device" >&2
  ls -l "$device" >&2
  echo 'Add yourself to the dialout group and log in again: sudo usermod -aG dialout "$USER"' >&2
  exit 1
fi

# -- CAN preflight (dexterous hand) -------------------------------------------
can_iface="${LINKERHAND_CAN_IFACE:-can2}"
if [[ ! -e "/sys/class/net/$can_iface" ]]; then
  echo "CAN interface not found: $can_iface" >&2
  echo "Connect the XCAN-USB/CAN adapter and bring the interface up first:" >&2
  echo "  sudo ip link set $can_iface type can bitrate 1000000 && sudo ip link set $can_iface up" >&2
  echo "If the interface name differs, run LINKERHAND_CAN_IFACE=can0 ./start.sh (and update can_iface in the manifest too)." >&2
  exit 1
fi
can_state="$(cat "/sys/class/net/$can_iface/operstate" 2>/dev/null || echo down)"
if [[ "$can_state" != "up" ]]; then
  echo "CAN interface is not up: $can_iface (state=$can_state)" >&2
  echo "  sudo ip link set $can_iface type can bitrate 1000000 && sudo ip link set $can_iface up" >&2
  exit 1
fi

# -- Device occupancy preflight -----------------------------------------------
if [[ "${SKIP_DEVICE_PREFLIGHT:-0}" != "1" ]]; then
  conflicts=()
  if command -v fuser >/dev/null 2>&1 && fuser -s "$device" 2>/dev/null; then
    holders="$(fuser "$device" 2>/dev/null | tr -s ' ' | sed 's/^ *//')"
    conflicts+=("serial port $device is held by a process (PID: ${holders:-?})")
  fi
  if command -v pgrep >/dev/null 2>&1; then
    procs="$(pgrep -af 'orbbec_camera|gemini_330_series|dabai_dcw' 2>/dev/null | head -5 || true)"
    [[ -n "$procs" ]] && conflicts+=("an Orbbec camera driver process is already running:\n${procs}")
    procs="$(pgrep -af 'handeye-calibration/.*manage\.py' 2>/dev/null | head -5 || true)"
    [[ -n "$procs" ]] && conflicts+=("a hand-eye calibration process is running:\n${procs}")
  fi
  if (( ${#conflicts[@]} > 0 )); then
    echo "Device conflict detected: this boot will fail (primitives need exclusive access to the serial port, CAN, and camera)." >&2
    printf '  - %b\n' "${conflicts[@]}" >&2
    echo "" >&2
    echo "Stop the conflicting processes and retry; to confirm nothing is left (the command below should print nothing):" >&2
    echo "  pgrep -af 'orbbec_camera|manage.py'" >&2
    echo "Set SKIP_DEVICE_PREFLIGHT=1 to skip this check when safe." >&2
    exit 1
  fi
fi

router_pid=""
stack_started=0
run_dir="$ROOT/.run"
mkdir -p "$run_dir"
cleanup() {
  status=$?
  trap - EXIT INT TERM
  if [[ "$stack_started" == "1" ]]; then rbnx shutdown -f "$manifest" >/dev/null 2>&1 || true; fi
  if [[ -n "$router_pid" ]]; then
    kill -TERM "$router_pid" 2>/dev/null || true
    wait "$router_pid" 2>/dev/null || true
  fi
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
router_ready() {
  "$RBNX_PYTHON" - <<'PYPORT'
import socket
try:
    with socket.create_connection(("127.0.0.1", 7447), timeout=0.25): pass
except OSError:
    raise SystemExit(1)
PYPORT
}
if [[ "$RMW_IMPLEMENTATION" == "rmw_zenoh_cpp" ]] && ! router_ready; then
  prefix="$(ros2 pkg prefix rmw_zenoh_cpp 2>/dev/null || true)"
  router_bin="${ROBONIX_ZENOH_ROUTER_BIN:-$prefix/lib/rmw_zenoh_cpp/rmw_zenohd}"
  if [[ ! -x "$router_bin" ]]; then
    echo "rmw_zenohd not found: $router_bin" >&2
    echo "Install Humble's rmw_zenoh_cpp or set ROBONIX_ZENOH_ROUTER_BIN." >&2
    exit 1
  fi
  "$router_bin" >"$run_dir/rmw_zenohd.log" 2>&1 &
  router_pid=$!
  for _ in $(seq 1 40); do
    if router_ready; then break; fi
    if ! kill -0 "$router_pid" 2>/dev/null; then tail -80 "$run_dir/rmw_zenohd.log" >&2 || true; exit 1; fi
    sleep 0.25
  done
  if ! router_ready; then echo "rmw_zenohd did not listen on 127.0.0.1:7447 within 10 seconds." >&2; exit 1; fi
fi

echo "Starting Robonix: $manifest"
echo "U2CAN serial port: $device"
echo "CAN interface: $can_iface"
stack_started=1
rbnx boot -v -f "$manifest" "$@"
