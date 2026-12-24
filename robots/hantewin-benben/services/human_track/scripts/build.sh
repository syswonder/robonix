#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# human_track build phase — native Jetson only (YOLO needs local CUDA).
#
#   1. `rbnx codegen --mcp` generates atlas/contract protobuf + MCP bindings
#      for the driver + track contracts under rbnx-build/codegen.
#   2. Export weights/yolo11n.pt → FP16 ONNX using a package-local venv, then
#      build weights/yolo11n.fp16.engine with the host `trtexec`.
#   3. Compile the standalone C++ TensorRT/ROS2 node into
#      rbnx-build/bin/human_track_node.
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

CLEAN="${RBNX_BUILD_CLEAN:-}"
if [[ "$CLEAN" == "1" ]]; then
    echo "[human_track/build] clean: removing rbnx-build/"
    rm -rf rbnx-build
fi
mkdir -p rbnx-build/data

# ── 1. Codegen (Atlas MCP bindings) ──────────────────────────────────────
if command -v rbnx >/dev/null 2>&1; then
    FLAGS=(--mcp)
    [[ "$CLEAN" == "1" ]] && FLAGS+=(--clean)
    echo "[human_track/build] rbnx codegen ${FLAGS[*]}"
    rbnx codegen -p "$PKG" "${FLAGS[@]}"
else
    echo "[human_track/build] WARNING: rbnx not in PATH — skipping proto codegen" >&2
fi

# ── 2. YOLO model: .pt → FP16 ONNX → TensorRT FP16 engine ────────────────
WEIGHTS="$PKG/weights/yolo11n.pt"
ONNX="$PKG/weights/yolo11n.onnx"
ENGINE="$PKG/weights/yolo11n.fp16.engine"

if [[ ! -f "$WEIGHTS" ]]; then
    # Source weights are not committed to the repo; fetch from the Robonix Hub
    # asset library (ai_weights) with SHA-256 pinning and a local cache under
    # ~/.cache/robonix/assets/. Fill HUMAN_TRACK_YOLO_URL / HUMAN_TRACK_YOLO_SHA256
    # (or the defaults below) once the asset is approved on Hub.
    ASSET_URL="${HUMAN_TRACK_YOLO_URL:-https://hub.robonix.cn/download/robot-assets/ai_weights/hantewin-benben-yolo11n/v1/yolo11n.pt}"
    ASSET_SHA256="${HUMAN_TRACK_YOLO_SHA256:-}"
    CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"
    mkdir -p "$CACHE_DIR" "$PKG/weights"
    CACHED="$CACHE_DIR/yolo11n.pt"
    if [[ ! -f "$CACHED" ]]; then
        echo "[human_track/build] downloading yolo11n.pt from Robonix Hub"
        curl -fL --retry 3 "$ASSET_URL" -o "$CACHED.part"
        if [[ -n "$ASSET_SHA256" ]]; then
            echo "${ASSET_SHA256}  ${CACHED}.part" | sha256sum -c -
        else
            echo "[human_track/build] WARNING: HUMAN_TRACK_YOLO_SHA256 unset; skipping checksum" >&2
        fi
        mv "$CACHED.part" "$CACHED"
    fi
    cp "$CACHED" "$WEIGHTS"
fi

# The ONNX export step needs host torch/ultralytics + an isolated venv with
# onnx. Skip all of it when a ready ONNX is already shipped (offline build:
# only trtexec + the C++ toolchain are needed below).
if [[ ! -f "$ONNX" || "$WEIGHTS" -nt "$ONNX" ]]; then
    PY="${HUMAN_TRACK_PYTHON:-python3}"
    echo "[human_track/build] verifying YOLO export deps with $PY"
    "$PY" - <<'PY'
import importlib
missing = []
for mod in ("torch", "ultralytics", "cv2", "numpy"):
    try:
        importlib.import_module(mod)
    except Exception as e:  # noqa: BLE001
        missing.append(f"{mod}: {e}")
if missing:
    import sys
    for m in missing:
        print(f"[human_track/build] ERROR: missing {m}", file=sys.stderr)
    sys.exit(1)
import torch
print(f"[human_track/build] torch={torch.__version__} cuda={torch.cuda.is_available()}")
PY

    # Isolated export venv: inherits system torch/ultralytics read-only and
    # only installs `onnx` inside rbnx-build/export-venv (never touches system
    # Python or ~/.local / ~/.config).
    EXPORT_VENV="$PKG/rbnx-build/export-venv"
    EXPORT_PY="$EXPORT_VENV/bin/python"
    if [[ ! -x "$EXPORT_PY" ]]; then
        echo "[human_track/build] creating isolated venv $EXPORT_VENV"
        "$PY" -m venv --system-site-packages "$EXPORT_VENV"
    fi
    if ! "$EXPORT_PY" -c "import onnx" >/dev/null 2>&1; then
        echo "[human_track/build] installing onnx into isolated venv (no system changes)"
        "$EXPORT_PY" -m pip install --quiet --no-deps "onnx==1.17.0"
    fi
    "$EXPORT_PY" -c "import onnx; print(f'[human_track/build] isolated onnx={onnx.__version__}')"

    echo "[human_track/build] exporting FP16 ONNX -> $ONNX"
    YOLO_AUTOINSTALL=false YOLO_CONFIG_DIR="$PKG/rbnx-build/ultralytics-config" \
        "$EXPORT_PY" "$PKG/scripts/export_onnx.py" \
        --weights "$WEIGHTS" --output "$ONNX"
else
    echo "[human_track/build] using existing ONNX $ONNX (skipping export deps)"
fi

if [[ ! -f "$ENGINE" || "$ONNX" -nt "$ENGINE" ]]; then
    if ! command -v trtexec >/dev/null 2>&1; then
        echo "[human_track/build] ERROR: trtexec not found (TensorRT required)" >&2
        exit 1
    fi
    echo "[human_track/build] building TensorRT engine -> $ENGINE (may take minutes)"
    mkdir -p "$PKG/rbnx-build"
    if ! trtexec --onnx="$ONNX" --saveEngine="$ENGINE.tmp" \
            --memPoolSize=workspace:2048M \
            > "$PKG/rbnx-build/trtexec.log" 2>&1; then
        tail -30 "$PKG/rbnx-build/trtexec.log" >&2
        rm -f "$ENGINE.tmp"
        echo "[human_track/build] ERROR: trtexec failed (log: $PKG/rbnx-build/trtexec.log)" >&2
        exit 1
    fi
    mv -f "$ENGINE.tmp" "$ENGINE"
fi

# ── 3. Build standalone C++ TensorRT/ROS2 node ────────────────────────────
ROS_DISTRO="${ROS_DISTRO:-humble}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "[human_track/build] ERROR: ROS 2 not found at $ROS_SETUP" >&2
    exit 2
fi
# shellcheck disable=SC1091
set +u; source "$ROS_SETUP"; set -u

echo "[human_track/build] compiling C++ node"
cmake -S "$PKG/cpp" -B "$PKG/rbnx-build/cpp-build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$PKG/rbnx-build/cpp-build" -j"$(nproc)"
cmake --install "$PKG/rbnx-build/cpp-build" --prefix "$PKG/rbnx-build"

if [[ -f "$PKG/tests/fixtures/bus.jpg" ]]; then
    echo "[human_track/build] C++ detector sanity check (bus.jpg)"
    "$PKG/rbnx-build/bin/human_track_node" \
        --engine "$ENGINE" --test-image "$PKG/tests/fixtures/bus.jpg" >/dev/null
fi

touch "$PKG/rbnx-build/.rbnx-built"
echo "[human_track/build] done."
