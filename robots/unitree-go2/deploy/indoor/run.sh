#!/usr/bin/env bash
# Foreground attended session. Each launch gets separate logs, IPC and resolved files.
set -eo pipefail
umask 077
source "$(dirname "$0")/runtime.sh"
go2_indoor_link
cal="${GO2_TIME_CALIBRATION:-}"
if [[ -z "$cal" && -r "$indoor/last-calibration" ]]; then
    read -r cal < "$indoor/last-calibration"
fi
if [[ -z "$cal" || ! -f "$cal" ]]; then
    echo 'Run ./go2 calibrate or supply GO2_TIME_CALIBRATION from the current robot.' >&2
    exit 2
fi
cal="$(realpath -e "$cal")"
visit="$(python3 "$indoor_dir/profile_go2.py" "$@")"
echo "Session logs and manifest: $visit"
cd "$visit"
mkdir -p tmp/indoor ros-home ros-log "$go2_root/rbnx-build/run"
export ROS_HOME="$visit/ros-home" ROS_LOG_DIR="$visit/ros-log" TMPDIR=/tmp
# Legacy stop helpers must only see processes and /tmp in this deployment.
# DDS uses the operator-selected NIC. No host networking changes.
exec bwrap --die-with-parent --unshare-pid --unshare-ipc --ro-bind / / \
    --bind "$indoor" "$indoor" --bind "$go2_root/rbnx-build/run" "$go2_root/rbnx-build/run" \
    --bind "$visit/tmp" /tmp --ro-bind "$cal" /tmp/current-go2.json \
    --proc /proc --dev /dev --tmpfs /dev/shm --chdir "$visit" \
    bash -ec '
        source "$ROBONIX_DEPLOY_DIR/scripts/runtime_lease.sh"
        go2_runtime_lease_acquire "$ROBONIX_DEPLOY_DIR/rbnx-build/run" indoor-slam
        rbnx update -y > update.log 2>&1 || { tail -30 update.log; exit 1; }
        exec python3 "$ROBONIX_DEPLOY_DIR/deploy/indoor/hardware.py"
    '
