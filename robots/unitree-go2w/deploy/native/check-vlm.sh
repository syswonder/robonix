#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh" || exit 2
source "$GO2_NATIVE_ROOT/deploy/native/vlm-env.sh"
load_robonix_vlm_env "$HOME/.config/robonix/env" || exit 2
exec "$GO2_SDK_PYTHON" "$GO2_NATIVE_ROOT/deploy/native/check_vlm.py" "$@"
