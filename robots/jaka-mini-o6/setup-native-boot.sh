#!/usr/bin/env bash
# One-time host setup for the dockerless deployment:
#   1. ROS 2 runtime deps (rmw-zenoh-cpp, robot-state-publisher + nav/sensor msgs)
#   2. systemd-owned Zenoh router (rmw_zenohd) on tcp/127.0.0.1:7447
# After this, boot from the main repo root with
# `rbnx boot -f robots/jaka-mini-o6/robonix_manifest.yaml` (from a shell that
# has sourced .vlmkey and exported ROBONIX_SOURCE_PATH) or
# `bash robots/jaka-mini-o6/start.sh` — both reuse the systemd router.
#
# Run with sudo in a real terminal:   sudo bash setup-native-boot.sh
set -euo pipefail

[[ $EUID -eq 0 ]] || { echo "must run with sudo" >&2; exit 1; }
DEPLOY_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "[setup] installing ROS 2 runtime deps (rmw-zenoh-cpp, robot-state-publisher, nav/sensor msgs)"
apt-get install -y ros-humble-rmw-zenoh-cpp ros-humble-robot-state-publisher ros-humble-nav-msgs ros-humble-sensor-msgs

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

echo "[setup] installing udev rule for the CH340 USB hand adapter"
# Only needed for the direct USB-RS485 alternative (o6_hand transport: rs485,
# modbus_port: /dev/serial/by-id/...). The default transport (jaka_rs485) goes
# through the JAKA controller end RS485L and needs no USB serial adapter. The
# CH340 (1a86:7523) stock rule leaves the device root:dialout 0660, which needs
# a dialout re-login to take effect; give it to `plugdev` instead — the login
# user is normally already in it.
cat > /etc/udev/rules.d/70-ch340-o6-hand.rules <<'EOF'
# LinkerHand O6 USB serial adapter (CH340)
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", GROUP="plugdev", MODE="0660", SYMLINK+="ttyO6"
EOF
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --action=change || true

echo
echo "[setup] done. Reboot the stack with either:"
echo "  bash robots/jaka-mini-o6/start.sh    # from the main repo root"
echo "  source robots/jaka-mini-o6/.vlmkey && export ROBONIX_SOURCE_PATH=\$(pwd -P) \\"
echo "    rbnx boot -f robots/jaka-mini-o6/robonix_manifest.yaml   # bare boot"
