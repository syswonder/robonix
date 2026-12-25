#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/deploy/native/env.sh"
set +u
source /opt/ros/foxy/setup.bash
source "$CYCLONEDDS_SETUP"
source "$GO2_NATIVE_BUILD/ros/install/setup.bash"
set -u
export LD_LIBRARY_PATH="/usr/local/lib:${LD_LIBRARY_PATH:-}"
exec "$@"
