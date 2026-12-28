#!/usr/bin/env bash
# Bounded wrapper for the subscription-only Go2 source-clock probe.

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
readonly ROS_SETUP="${ROS_SETUP_FILE:-/opt/ros/humble/setup.bash}"
readonly UNITREE_SETUP="${UNITREE_ROS2_SETUP:-${PROJECT_ROOT}/rbnx-build/unitree_ros2/install/setup.bash}"
STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
OUTPUT_DIR="${1:-${PROJECT_ROOT}/logs/go2-readonly/${STAMP}-time-probe}"
DURATION_SECONDS="${2:-${GO2_TIME_PROBE_DURATION_SECONDS:-75}}"
# A 10-minute Go2 + MID-360 run commonly exceeds 300k aggregate samples.
# Keep the default bounded while allowing the documented short-run gate to
# reach its duration instead of terminating at the sample cap.
MAX_SAMPLES="${GO2_TIME_PROBE_MAX_SAMPLES:-500000}"

cat <<'BANNER'
=======================================================================
  Read timestamps from Go2, NX and MID-360 sources.
  The probe subscribes to four streams and a fallback stream.
  It never publishes or calls the Unitree API.
  It leaves the system clock and time services alone.
=======================================================================
BANNER

for value in "${DURATION_SECONDS}" "${MAX_SAMPLES}"; do
  if [[ ! "${value}" =~ ^[1-9][0-9]*$ ]]; then
    printf 'Expected a positive integer for duration and max-samples, got %q.\n' "${value}" >&2
    exit 2
  fi
done
if (( DURATION_SECONDS > 86400 || MAX_SAMPLES > 10000000 )); then
  printf 'Duration must be at most 86400 seconds and max-samples at most 10000000.\n' >&2
  exit 2
fi

for command in python3 realpath timeout; do
  command -v "${command}" >/dev/null 2>&1 || {
    printf 'Missing command %s. No data collected.\n' "${command}" >&2
    exit 127
  }
done

OUTPUT_DIR="$(realpath -m -- "${OUTPUT_DIR}")"
case "${OUTPUT_DIR}" in
  "${PROJECT_ROOT}/logs/"*) ;;
  *)
    printf 'Choose an output directory under %s/logs/.\n' "${PROJECT_ROOT}" >&2
    exit 2
    ;;
esac

source_setup_or_exit() {
  local label="$1"
  local setup_file="$2"
  local source_status

  if [[ ! -r "${setup_file}" ]]; then
    printf 'Missing %s setup script at %s. No subscriptions created.\n' \
      "${label}" "${setup_file}" >&2
    exit 127
  fi

  # ROS-generated setup files may inspect variables that are not defined in a
  # clean shell.  Disable nounset only while sourcing, then restore the
  # wrapper's fail-closed `set -u` policy before any probe process can start.
  set +u
  # shellcheck disable=SC1090
  if source "${setup_file}"; then
    source_status=0
  else
    source_status=$?
  fi
  set -u

  if (( source_status != 0 )); then
    printf 'Failed to load %s setup (status %d) from %s. No subscriptions created.\n' \
      "${label}" "${source_status}" "${setup_file}" >&2
    exit 127
  fi
}

source_setup_or_exit "ROS 2" "${ROS_SETUP}"
source_setup_or_exit "Unitree ROS 2 overlay" "${UNITREE_SETUP}"

outer_timeout=$((DURATION_SECONDS + 15))
set +e
timeout --signal=TERM --kill-after=15s --preserve-status "${outer_timeout}s" \
  python3 "${SCRIPT_DIR}/probe_go2_time_readonly.py" \
    --output-dir "${OUTPUT_DIR}" \
    --duration-seconds "${DURATION_SECONDS}" \
    --max-samples "${MAX_SAMPLES}" \
    --primary-topic "${GO2_TIME_PRIMARY_TOPIC:-/sportmodestate}" \
    --fallback-topic "${GO2_TIME_FALLBACK_TOPIC:-/lf/sportmodestate}" \
    --cloud-topic "${GO2_TIME_CLOUD_TOPIC:-/utlidar/cloud}" \
    --imu-topic "${GO2_TIME_IMU_TOPIC:-/utlidar/imu}" \
    --odom-topic "${GO2_TIME_ODOM_TOPIC:-/utlidar/robot_odom}"
status=$?
set -e

if (( status == 130 || status == 143 )); then
  if [[ -s "${OUTPUT_DIR}/summary.json" ]]; then
    printf 'Probe interrupted (status %d). Read-only evidence saved to %s\n' \
      "${status}" "${OUTPUT_DIR}/summary.json" >&2
  else
    printf 'Probe interrupted (status %d). Missing summary.json in %s\n' \
      "${status}" "${OUTPUT_DIR}" >&2
  fi
  exit "${status}"
fi
if (( status == 124 || status == 137 )); then
  printf 'Outer timeout (status %d). Evidence may be incomplete in %s\n' \
    "${status}" "${OUTPUT_DIR}" >&2
  exit 1
fi
exit "${status}"
