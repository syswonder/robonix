#!/usr/bin/env bash
# Deployment build entry: first prepare a venv inside the deployment (grpcio / grpcio-tools
# needed by codegen, and mcp / fastmcp / pyyaml needed by robonix_api at import time), then
# build the packages declared in the manifest.
#
# Why a separate venv
# -------------------
# Build-time protobuf is 6.x, while the system python3 may have another version installed
# (site machines, images like JetPack often pin protobuf below 5). Installing into .venv
# with --system-site-packages has the effect:
#   * the pin in the venv comes first in sys.path, so codegen always uses it;
#   * other system packages (this machine has no ROS 2, but other tools may) remain visible.
# The system python3 itself is not changed at all; the primitive runtime (scripts/start.sh)
# still uses python3 as before.
#
# Note: .venv only takes effect at **build** time (the PATH / RBNX_CODEGEN_PYTHON exported
# below are not preserved across shells). If mcp / fastmcp are also missing at runtime, before
# starting you must either `export PATH="$PWD/.venv/bin:$PATH"` in the same shell, or change
# start.sh's interpreter to .venv/bin/python -- see the repository README "Build" section.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")/.." && pwd)"
REPO_ROOT="$(cd "$DEPLOY_DIR/../.." && pwd -P)"
# The primitive is referenced through ${ROBONIX_SOURCE_PATH}; default it to this
# repo root (the registered rbnx source path may point at another checkout).
export ROBONIX_SOURCE_PATH="${ROBONIX_SOURCE_PATH:-$REPO_ROOT}"
VENV="$DEPLOY_DIR/.venv"

if ! command -v rbnx >/dev/null 2>&1; then
  echo "[build] rbnx not found (PATH=$PATH)" >&2
  echo "  Install the CLI tool following the Robonix installation instructions, then rerun this script." >&2
  exit 1
fi

if [[ ! -x "$VENV/bin/python" ]]; then
  echo "[build] Creating build environment $VENV"
  if ! python3 -m venv --system-site-packages "$VENV"; then
    echo "[build] Failed to create venv." >&2
    echo "  On Debian/Ubuntu this is usually a missing python3-venv: apt install python3-venv" >&2
    exit 1
  fi
fi

# Versions aligned with robonix codegen: grpcio-tools generates stubs, protobuf is the
# runtime serialization library; both must import together with robonix_api. Install on
# every build so the pins in .venv match the script (pip is a no-op if already installed, fast).
"$VENV/bin/pip" install -q \
  grpcio==1.80.0 protobuf==6.33.6 "mcp>=1.27,<2" "fastmcp>=3,<5" "pyyaml>=6" \
  grpcio-tools==1.76.0 \
  "typing_extensions>=4.0"

# The package's scripts/build.sh invokes bare `python3` (syntax self-check) and rbnx codegen
# (the latter reads RBNX_CODEGEN_PYTHON), so point both at the venv.
export RBNX_CODEGEN_PYTHON="$VENV/bin/python"
export PATH="$VENV/bin:$PATH"

# Local first: if a gitignored <repo>/robonix_manifest.local.yaml exists
# (e.g. temporarily pointing a package at a neighboring checkout), use it; otherwise use
# the committed manifest. The manifest's primitive uses a local path:
# ${ROBONIX_SOURCE_PATH}/primitives/plc/hdu_cass_plc.
MANIFEST="$DEPLOY_DIR/robonix_manifest.local.yaml"
[[ -f "$MANIFEST" ]] || MANIFEST="$DEPLOY_DIR/robonix_manifest.yaml"
if [[ ! -f "$MANIFEST" ]]; then
  echo "[build] Manifest not found: $DEPLOY_DIR/robonix_manifest{,.local}.yaml" >&2
  exit 1
fi

rbnx build -f "$MANIFEST"
