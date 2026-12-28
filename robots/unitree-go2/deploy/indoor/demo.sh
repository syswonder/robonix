#!/usr/bin/env bash
# No robot access. The demo has its own network (loopback only), PIDs,
# service logs, ROS graph, Atlas database, map directory and processes.
set -eo pipefail
umask 077
source "$(dirname "$0")/runtime.sh"
source "$UNITREE_ROS2_SETUP"
mkdir -p "$indoor/demos"
demo="$(mktemp -d "$indoor/demos/room.XXXXXXXX")"
echo "Private simulation · $demo"
mkdir -p "$demo"/{tmp/indoor,ros-home,ros-log,robonix-home,logs}
ln -s "$indoor/services" "$demo/services"
ln -s "$indoor/client" "$demo/client"
ln -s "$indoor/bin" "$demo/bin"
export GO2_INDOOR_HOME="$demo" ROBONIX_HOME="$demo/robonix-home"
export ROS_HOME="$demo/ros-home" ROS_LOG_DIR="$demo/ros-log" TMPDIR=/tmp
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=147 GO2_NETWORK_INTERFACE=lo GO2_ALLOW_MOTION=0
export GO2_OPERATOR_PRESENT=0 GO2_SAFETY_ACK="" GO2_INDOOR_HOLD_ZERO=0
unset GO2_ALLOWED_MODES GO2_STAGED_NAV2_RUNTIME_ACK
export GO2_ALLOWED_STATE_MARKERS=2010  # Matches only the synthetic samples in room.py
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS DISPLAY WAYLAND_DISPLAY
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>110</MaxAutoParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
mounts=()
launcher=(bwrap)
packages=(robonix/robots/unitree-go2/primitives/go2_chassis
          robonix/primitives/description/robot_description service-pcld2lscan-rbnx
          robonix/services/{mapping,navigation,client_gateway})
if [[ " $* " == *" --client "* ]]; then
    packages+=(robonix/services/speech robonix/primitives/audio/client_bridge)
    if [[ " $* " == *" --interactive "* ]]; then
        launcher=(/usr/bin/python3 "$indoor_dir/demo_web.py")
    else
        unset DBUS_SESSION_BUS_ADDRESS XDG_RUNTIME_DIR
        export PULSE_SERVER=unix:/tmp/no-pulse ALSA_CONFIG_PATH=/usr/share/alsa/alsa.conf
        if [[ -n "${GO2_DEMO_VOICE_DIR:-}" ]]; then
            export ROBONIX_CLIENT_REVERSE_AUDIO=1
            samples="$(realpath -e "$GO2_DEMO_VOICE_DIR")"
            mkdir "$demo/voice"
            mounts+=(--ro-bind "$samples" "$demo/voice")
            export GO2_DEMO_VOICE_DIR="$demo/voice"
        else
            export ROBONIX_CLIENT_REVERSE_AUDIO=0
        fi
    fi
fi
for package in "${packages[@]}"; do
    for dir in data logs runtime; do
        target="$indoor/services/$package/rbnx-build/$dir"
        private="$demo/logs/$package/$dir"
        mkdir -p "$target" "$private"
        mounts+=(--bind "$private" "$target")
    done
done
exec "${launcher[@]}" --die-with-parent --unshare-net --unshare-pid --unshare-ipc \
    --ro-bind / / --bind "$demo" "$demo" "${mounts[@]}" --bind "$demo/tmp" /tmp \
    --proc /proc --dev /dev --tmpfs /dev/shm --chdir "$demo" \
    bash -ec 'rbnx setup "$ROBONIX_SOURCE_PATH" > setup.log; exec python3 "$1/demo.py" "${@:2}"' go2-demo "$indoor_dir" "$@"
