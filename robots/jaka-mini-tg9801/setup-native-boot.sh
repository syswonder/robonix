#!/usr/bin/env bash
# One-time host setup for the dockerless deployment:
#   1. ROS 2 runtime deps (robot-state-publisher + nav/sensor msgs)
#   2. systemd-owned Zenoh router (rmw_zenohd) on tcp/127.0.0.1:7447
# After this, boot from the main repo root with
# `rbnx boot -f robots/jaka-mini-tg9801/robonix_manifest.yaml` (from a shell
# that has sourced .vlmkey) or `bash robots/jaka-mini-tg9801/start.sh` — both
# reuse the systemd router.
#
# Run with sudo in a real terminal:   sudo bash setup-native-boot.sh
set -euo pipefail

[[ $EUID -eq 0 ]] || { echo "must run with sudo" >&2; exit 1; }
DEPLOY_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "[setup] installing ROS 2 runtime deps (robot-state-publisher, nav/sensor msgs)"
apt-get install -y ros-humble-robot-state-publisher ros-humble-nav-msgs ros-humble-sensor-msgs

echo "[setup] installing rbnx-zenoh-router systemd service"
# The unit's User= is a placeholder; bind it to the sudo invoker.
sed "s/^User=.*/User=${SUDO_USER:-nvidia}/" \
  "$DEPLOY_DIR/rbnx-zenoh-router.service" > /etc/systemd/system/rbnx-zenoh-router.service
systemctl daemon-reload
systemctl enable rbnx-zenoh-router
# If a start.sh-owned router currently holds 7447, the unit keeps retrying
# (StartLimitIntervalSec=0) and binds as soon as the port frees.
systemctl restart rbnx-zenoh-router || true
sleep 1
systemctl --no-pager --lines=5 status rbnx-zenoh-router || true

echo
echo "[setup] done. Reboot the stack with either:"
echo "  bash robots/jaka-mini-tg9801/start.sh    # from the main repo root"
echo "  source .vlmkey && ROBONIX_SOURCE_PATH=\$(pwd -P) \\"
echo "    rbnx boot -f robots/jaka-mini-tg9801/robonix_manifest.yaml   # bare boot"
