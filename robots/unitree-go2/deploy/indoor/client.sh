#!/usr/bin/env bash
# Run the pinned desktop Client without importing the ROS 2 Python environment.
set -eo pipefail
indoor="${GO2_INDOOR_HOME:-$HOME/.local/share/robonix/go2-indoor}"
python="$indoor/client/bin/python"
if [[ ! -x "$python" || ! -x "$indoor/bin/robonix-liaison" ]]; then
    echo "Run ./go2 setup --client from the Go2 checkout first." >&2
    exit 2
fi
unset PYTHONHOME VIRTUAL_ENV AMENT_PREFIX_PATH ROBONIX_LIAISON_ENDPOINT
export PYTHONNOUSERSITE=1 PYTHONPATH="$indoor/services/robonix-client/src"
export NO_PROXY="127.0.0.1,localhost,${NO_PROXY:-}" no_proxy="127.0.0.1,localhost,${no_proxy:-}"
export ROBONIX_CLIENT_SETTINGS="$indoor/state/client/settings.yaml"
export ROBONIX_CLIENT_MIC_NODE_ID=audio_client_bridge ROBONIX_CLIENT_SPEAKER_NODE_ID=audio_client_bridge
mkdir -p "$indoor/state/client"
echo "Robonix Client · http://127.0.0.1:7860/"
exec "$python" -m robonix_client --robot-host 127.0.0.1 --atlas-port 50051 \
    --host 127.0.0.1 --port 7860 --audio-server-bind-host 127.0.0.1 "$@"
