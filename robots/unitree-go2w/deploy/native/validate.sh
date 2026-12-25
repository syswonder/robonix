#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
for script in "$root"/deploy/native/*.sh "$root/primitives/go2w_native/scripts/start.sh"; do
  bash -n "$script"
done
# The tunnel tests use Atlas and audio bindings from the chassis package.
chassis="$root/primitives/go2w_chassis_motion"
if [[ ! -f "$chassis/rbnx-build/codegen/proto_gen/atlas_pb2.py" ]]; then
  rbnx codegen -p "$chassis" --mcp --python "${RBNX_CODEGEN_PYTHON:-${GO2_SDK_PYTHON:-python3.11}}"
fi
PYTHONDONTWRITEBYTECODE=1 "${GO2_SDK_PYTHON:-python3.11}" -m unittest discover -s "$root/deploy/native" -p 'test_*.py' -v
temporary="$(mktemp -d)"
trap 'rm -rf -- "$temporary"' EXIT
g++ -std=c++17 -Wall -Wextra -Wconversion -Werror -pthread \
  -I"$root/primitives/go2w_native/driver/include" \
  "$root/primitives/go2w_native/driver/tests/test_camera_ipc.cpp" \
  -o "$temporary/camera-ipc"
"$temporary/camera-ipc"
echo "Native offline validation passed; no ROS graph or hardware connection was opened."
