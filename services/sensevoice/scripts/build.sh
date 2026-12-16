#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# SenseVoice service build phase.
#
# Robonix package convention: every Python package gets a uv-managed venv
# under rbnx-build/. Build phase installs deps + runs codegen + downloads
# the SenseVoice-small model. Runtime (`start:`) only activates the venv and
# serves; no model downloads at runtime.
set -euo pipefail
# Use TUNA mirror for pip / uv when on a domestic (CN) network. Override via env.
: "${UV_INDEX_URL:=https://pypi.tuna.tsinghua.edu.cn/simple}"
: "${PIP_INDEX_URL:=https://pypi.tuna.tsinghua.edu.cn/simple}"
export UV_INDEX_URL PIP_INDEX_URL
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

BUILD="rbnx-build"
VENV="$BUILD/venv"

if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
    echo "[build] clean: removing $BUILD"
    rm -rf "$BUILD"
fi

# ── 1. uv venv + deps (workspace uv.lock) ───────────────────────────────────
if ! command -v uv >/dev/null 2>&1; then
    echo "[build] error: 'uv' not found on PATH. Install: https://docs.astral.sh/uv/" >&2
    exit 1
fi
[[ -d "$VENV" ]] || uv venv "$VENV"
echo "[build] uv sync (pyproject.toml → $VENV)"
VIRTUAL_ENV="$PKG/$VENV" uv sync --active --no-managed-python

# ── 2. Codegen (.proto + grpc stubs → rbnx-build/codegen/) ──────────────────
echo "[build] rbnx codegen"
RBNX_CODEGEN_PYTHON="$PKG/$VENV/bin/python" \
    PATH="$PKG/$VENV/bin:$PATH" \
    rbnx codegen --mcp -p "$PKG"

# The service imports the gRPC stubs at startup. Verify the generated Python
# roots now so a missing runtime PYTHONPATH cannot degrade into a 60-second
# Atlas registration timeout during `rbnx boot`.
CODEGEN_PYTHONPATH="$PKG/$BUILD/codegen/proto_gen:$PKG/$BUILD/codegen/robonix_mcp_types"
PYTHONPATH="$CODEGEN_PYTHONPATH:${PYTHONPATH:-}" "$VENV/bin/python" - <<'PY'
import asr_pb2
import audio_pb2
import robonix_contracts_pb2
import robonix_contracts_pb2_grpc

print("[build] generated SenseVoice gRPC imports OK")
PY

# ── 3. Pre-download the model (skip with SKIP_MODEL_DOWNLOAD=1) ──────────────
# Served from rbnx-build/models/SenseVoiceSmall so runtime init needs no
# network; if the dir is missing the backend falls back to the ModelScope ID
# (which resolves from the hub cache or downloads on first use).
if [[ "${SKIP_MODEL_DOWNLOAD:-}" != "1" ]]; then
    echo "[build] downloading SenseVoice-small (iic/SenseVoiceSmall)…"
    "$VENV/bin/python" - "$BUILD/models" <<'PY'
import sys
from modelscope import snapshot_download

snapshot_download("iic/SenseVoiceSmall", local_dir=sys.argv[1] + "/SenseVoiceSmall")
PY
fi

echo "[build] done."
