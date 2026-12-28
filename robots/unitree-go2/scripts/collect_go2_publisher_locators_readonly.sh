#!/usr/bin/env bash
# Bounded publisher-locator evidence collection.  No ROS publishers are made.

set -euo pipefail
umask 077

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
INTERFACE="${1:-${GO2_INTERFACE:-}}"
OUTPUT_DIR="${2:-${PROJECT_ROOT}/logs/go2-readonly/${STAMP}-publisher-locators}"
CAPTURE_SECONDS="${3:-${GO2_LOCATOR_CAPTURE_SECONDS:-20}}"
CAPTURE_MODE="${GO2_LOCATOR_PACKET_CAPTURE:-NO}"
PCAP_PACKET_LIMIT="${GO2_LOCATOR_PACKET_LIMIT:-20000}"
TCPDUMP_PRIVILEGE="${GO2_LOCATOR_TCPDUMP_PRIVILEGE:-DIRECT}"

cat <<'BANNER'
=============================================================================
  Read ROS writer GIDs and RTPS source addresses.
  The default only reads topic info for a bounded period.
  Set GO2_LOCATOR_PACKET_CAPTURE=YES for passive capture on the dedicated interface.
  The collector never publishes, invokes robot APIs or changes the network or clock.
=============================================================================
BANNER

for command in ros2 timeout realpath python3 ip awk; do
  command -v "${command}" >/dev/null 2>&1 || {
    printf 'Missing command %s. No data collected.\n' "${command}" >&2
    exit 127
  }
done
for value in "${CAPTURE_SECONDS}" "${PCAP_PACKET_LIMIT}"; do
  if [[ ! "${value}" =~ ^[1-9][0-9]*$ ]]; then
    printf 'Expected positive integers for capture-seconds and packet-limit, got %q.\n' \
      "${value}" >&2
    exit 2
  fi
done
if (( CAPTURE_SECONDS > 120 || PCAP_PACKET_LIMIT > 100000 )); then
  printf 'Capture is limited to 120 seconds and 100000 packets.\n' >&2
  exit 2
fi
case "${TCPDUMP_PRIVILEGE}" in
  DIRECT|SUDO_NONINTERACTIVE|PKEXEC)
    ;;
  *)
    printf 'Set GO2_LOCATOR_TCPDUMP_PRIVILEGE to DIRECT, SUDO_NONINTERACTIVE or PKEXEC.\n' >&2
    exit 2
    ;;
esac

OUTPUT_DIR="$(realpath -m -- "${OUTPUT_DIR}")"
case "${OUTPUT_DIR}" in
  "${PROJECT_ROOT}/logs/"*) ;;
  *)
    printf 'Choose an output directory under %s/logs/.\n' "${PROJECT_ROOT}" >&2
    exit 2
    ;;
esac
if [[ -e "${OUTPUT_DIR}" ]]; then
  printf 'Choose a new output directory. This one exists at %s\n' "${OUTPUT_DIR}" >&2
  exit 2
fi
mkdir -m 0700 -p -- "${OUTPUT_DIR}"

topics=(
  /sportmodestate
  /lf/sportmodestate
  /utlidar/imu
  /utlidar/robot_odom
  /utlidar/cloud
)
labels=(
  sport_primary
  sport_fallback
  mid360_imu
  mid360_odom
  mid360_cloud
)

{
  printf 'schema_version=1\n'
  printf 'mode=read-only\n'
  printf 'ros_topic_info_provides_ip=false\n'
  printf 'capture_enabled=%s\n' "${CAPTURE_MODE}"
  printf 'interface=%s\n' "${INTERFACE:-not-specified}"
  printf 'started_utc=%s\n' "${STAMP}"
} >"${OUTPUT_DIR}/metadata.txt"

for index in "${!topics[@]}"; do
  topic="${topics[index]}"
  label="${labels[index]}"
  set +e
  timeout --signal=INT --kill-after=2s 8s \
    ros2 topic info --no-daemon --verbose "${topic}" \
    >"${OUTPUT_DIR}/${label}.topic-info.txt" 2>&1
  status=$?
  set -e
  printf '%s topic-info status=%d\n' "${topic}" "${status}" \
    >>"${OUTPUT_DIR}/commands.status.txt"
done

cat >"${OUTPUT_DIR}/EVIDENCE_LIMITS.txt" <<'LIMITS'
ROS 2 publisher locator evidence limits
=======================================

`ros2 topic info --verbose` reports a DDS/RMW writer GID and QoS.  It does NOT
report or prove the publisher host IP address.  Do not infer an IP from node
name, topic name, interface selection, or participant discovery alone.

An IP conclusion requires a packet capture made in the same publisher session:
match the first 12 GID bytes to the RTPS header GUID prefix, then match GID
bytes 12..15 to the DATA/DATA_FRAG writerEntityId and read that packet's IPv4
source.  A GID may change after publisher/robot restart, so stale topic-info
must never be correlated with a later capture.

PCAP and topic samples are local field evidence under the ignored logs/
directory.  They may expose topology and sensor data; do not commit them.
LIMITS

if [[ "${CAPTURE_MODE}" != "YES" ]]; then
  printf 'Collected GID and QoS data only. The publisher IP remains unknown without a capture.\n'
  printf 'Evidence saved in %s\n' "${OUTPUT_DIR}"
  exit 0
fi

if [[ -z "${INTERFACE}" || ! "${INTERFACE}" =~ ^[A-Za-z0-9_.:-]+$ ]]; then
  printf 'Specify a valid dedicated network interface to capture packets.\n' >&2
  exit 2
fi
if [[ ! -d "/sys/class/net/${INTERFACE}" ]]; then
  printf 'No such network interface %s\n' "${INTERFACE}" >&2
  exit 2
fi
command -v tcpdump >/dev/null 2>&1 || {
  printf 'Missing tcpdump. No capture started.\n' >&2
  exit 127
}
declare -a tcpdump_command=(tcpdump)
if [[ "${TCPDUMP_PRIVILEGE}" == SUDO_NONINTERACTIVE ]]; then
  if (( EUID == 0 )); then
    printf 'Run the collector as a normal user. Grant privileges to tcpdump alone.\n' >&2
    exit 2
  fi
  command -v sudo >/dev/null 2>&1 || {
    printf 'Missing sudo. No capture started.\n' >&2
    exit 127
  }
  # Authentication must be completed explicitly before this script starts.
  # -n prevents a background password prompt from racing the bounded ROS
  # subscriptions; only tcpdump receives privilege and it immediately drops
  # packet-file ownership back to the invoking user via -Z below.
  tcpdump_command=(sudo -n -- tcpdump)
elif [[ "${TCPDUMP_PRIVILEGE}" == PKEXEC ]]; then
  if (( EUID == 0 )); then
    printf 'Run the collector as a normal user. Grant privileges to tcpdump alone.\n' >&2
    exit 2
  fi
  command -v pkexec >/dev/null 2>&1 || {
    printf 'Missing pkexec. No capture started.\n' >&2
    exit 127
  }
  # The desktop polkit agent owns authentication. Only tcpdump is elevated;
  # -Z below drops packet-file ownership and capture privileges to this user.
  tcpdump_command=(pkexec --user root tcpdump)
fi

interface_cidr="$({ ip -o -4 addr show dev "${INTERFACE}" || true; } \
  | awk '$4 == "192.168.123.99/24" || $4 == "192.168.123.18/24" {print $4}')"
if [[ -z "${interface_cidr}" ]]; then
  printf 'Capture requires %s to already have 192.168.123.99/24 or 192.168.123.18/24.\n' \
    "${INTERFACE}" >&2
  exit 2
fi
if ip -4 route show default dev "${INTERFACE}" | awk 'NF {found=1} END {exit !found}'; then
  printf 'Cannot capture on the dedicated interface %s with a default route.\n' \
    "${INTERFACE}" >&2
  exit 2
fi

pcap_path="${OUTPUT_DIR}/go2-rtps.pcap"
printf 'Capturing for %s seconds or %s packets without sending probes.\n' \
  "${CAPTURE_SECONDS}" "${PCAP_PACKET_LIMIT}"
set +e
timeout --signal=INT --kill-after=3s "${CAPTURE_SECONDS}s" \
  "${tcpdump_command[@]}" -i "${INTERFACE}" -nn -s 0 -c "${PCAP_PACKET_LIMIT}" \
    -Z "$(id -un)" -w "${pcap_path}" \
    'udp and net 192.168.123.0/24' \
    >"${OUTPUT_DIR}/tcpdump.stdout.txt" \
    2>"${OUTPUT_DIR}/tcpdump.stderr.txt" &
capture_pid=$!
set -e

cleanup_capture() {
  if kill -0 "${capture_pid}" 2>/dev/null; then
    kill -INT "${capture_pid}" 2>/dev/null || true
    wait "${capture_pid}" 2>/dev/null || true
  fi
}
trap cleanup_capture INT TERM EXIT

# Do not create the five subscriptions until tcpdump has opened the output
# file.  This closes the startup race that would otherwise lose the first
# (and sometimes only) DATA sample for a low-rate topic.
capture_ready=false
for _ in {1..300}; do
  # Some tcpdump/libpcap combinations buffer the global header until the
  # capture closes, so a successfully opened savefile can remain size zero
  # while packets are already being collected. Existence plus a live capture
  # process proves the savefile was opened without depending on flush timing.
  if kill -0 "${capture_pid}" 2>/dev/null && {
    [[ -e "${pcap_path}" ]] \
      || grep -Fq 'tcpdump: listening on ' \
        "${OUTPUT_DIR}/tcpdump.stderr.txt" 2>/dev/null
  }; then
    capture_ready=true
    break
  fi
  if ! kill -0 "${capture_pid}" 2>/dev/null; then
    break
  fi
  sleep 0.1
done
if [[ "${capture_ready}" != true ]]; then
  set +e
  wait "${capture_pid}"
  capture_status=$?
  set -e
  trap - INT TERM EXIT
  printf 'tcpdump failed to start (status %d). No ROS subscriptions created.\n' \
    "${capture_status}" >&2
  exit 1
fi

# Each echo creates only a short-lived subscription and is independently
# bounded.  Samples help ensure matching DATA packets occur during the PCAP.
for index in "${!topics[@]}"; do
  topic="${topics[index]}"
  label="${labels[index]}"
  set +e
  timeout --signal=INT --kill-after=2s 8s \
    ros2 topic echo "${topic}" --no-daemon --once --no-arr \
    >"${OUTPUT_DIR}/${label}.one-sample.txt" 2>&1
  status=$?
  set -e
  printf '%s topic-echo status=%d\n' "${topic}" "${status}" \
    >>"${OUTPUT_DIR}/commands.status.txt"
done

set +e
wait "${capture_pid}"
capture_status=$?
set -e
trap - INT TERM EXIT
printf 'tcpdump status=%d\n' "${capture_status}" \
  >>"${OUTPUT_DIR}/commands.status.txt"
if [[ ! -s "${pcap_path}" ]]; then
  printf 'No readable PCAP. Check tcpdump.stderr.txt. This script does not request sudo.\n' >&2
  exit 1
fi
chmod 0600 "${pcap_path}"

extract_publisher_gids() {
  awk '
    /^[[:space:]]*Endpoint type:[[:space:]]*PUBLISHER[[:space:]]*$/ {
      publisher = 1
      next
    }
    publisher && /^[[:space:]]*GID:/ {
      sub(/^[[:space:]]*GID:[[:space:]]*/, "")
      print
      publisher = 0
    }
    /^[[:space:]]*Endpoint type:/ { publisher = 0 }
  ' "$1"
}

for index in "${!labels[@]}"; do
  label="${labels[index]}"
  info_path="${OUTPUT_DIR}/${label}.topic-info.txt"
  mapfile -t gids < <(extract_publisher_gids "${info_path}")
  if (( ${#gids[@]} != 1 )); then
    printf '%s: expected one publisher GID, observed %d; no IP conclusion\n' \
      "${label}" "${#gids[@]}" >>"${OUTPUT_DIR}/correlation.status.txt"
    continue
  fi
  set +e
  python3 "${SCRIPT_DIR}/correlate_rtps_writer_locator.py" \
    --pcap "${pcap_path}" \
    --writer-gid "${gids[0]}" \
    --output "${OUTPUT_DIR}/${label}.correlation.json"
  status=$?
  set -e
  printf '%s correlation status=%d\n' "${label}" "${status}" \
    >>"${OUTPUT_DIR}/correlation.status.txt"
done

printf 'Read-only inspection finished in %s\n' "${OUTPUT_DIR}"
printf 'Use only writer_data_sources in correlation.json to identify the publisher address for this session.\n'
