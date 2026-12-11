#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Drive the full AIBOX NPU bundle pipeline end to end: zoo CLIP graph,
# self-exported yoloworld / mobilesam graphs, deploy (bundle + npu_meta.json
# + classes.txt) and checksums.txt. The vocabulary is --classes-file: the
# yoloworld graph bakes it at export and deploy writes the same list into
# npu_meta.json and classes.txt, so a re-run with a new file yields a
# consistent bundle by construction. The toolchain venvs come from
# prepare_aibox_npu_env.sh; the board-side numeric check (test_aibox_models.sh)
# and the release upload stay manual.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

WORK="${AIBOX_NPU_WORKDIR:-$HOME/aibox-npu}"
OUT_DIR=""
CLASSES_FILE=""
WEIGHTS_DIR=""
MOBILESAM_REPO=""
ZOO_DIR=""
IMAGE=""
FORCE=0

usage() {
    cat <<'EOF'
Usage: make_aibox_npu_bundle.sh --classes-file F [options]

Required:
  --classes-file F     vocabulary, one YOLO-World class name per line; baked
                       into the yoloworld graph and written to the bundle as
                       classes.txt / npu_meta.json "classes"

Options:
  --work-dir D         pipeline workdir (default $AIBOX_NPU_WORKDIR or
                       ~/aibox-npu); venv-export/ and venv-toolkit/ under it
                       come from prepare_aibox_npu_env.sh
  --out-dir D          bundle output dir (default <work-dir>/bundle)
  --weights-dir D      detector/SAM checkpoints: yolov8s-worldv2.pt and
                       mobile_sam.pt (default <work-dir>/weights; not
                       downloaded by any script — place them there)
  --mobilesam-repo D   pinned li041/MobileSAM checkout for the decoder export
                       (default <work-dir>/MobileSAM, commit 0cd7b9d)
  --zoo-dir D          rknn_model_zoo checkout, branch aibox-dualmap
                       (default <work-dir>/rknn-model-zoo)
  --image F            reference image for export/simulator checks
                       (default <zoo-dir>/examples/yolo_world/model/bus.jpg)
  --force              rebuild everything, including the class-independent
                       zoo CLIP and MobileSAM graphs

Without --force, the zoo CLIP and MobileSAM graphs are reused when already
built (the class vocabulary does not touch them); yoloworld always rebuilds.
EOF
}

die() {
    printf '[aibox-bundle] error: %s\n' "$*" >&2
    exit 1
}

info() {
    printf '[aibox-bundle] %s\n' "$*"
}

expand_home() {
    # The removal pattern must stay quoted: bash tilde-expands ${1#~/} into
    # $HOME/, which never matches the literal "~/" prefix and strips nothing.
    case "$1" in
        '~/'*) printf '%s/%s' "$HOME" "${1#"~/"}" ;;
        *) printf '%s' "$1" ;;
    esac
}

while (($#)); do
    case "$1" in
        --classes-file) CLASSES_FILE="$(expand_home "$2")"; shift 2 ;;
        --work-dir) WORK="$(expand_home "$2")"; shift 2 ;;
        --out-dir) OUT_DIR="$(expand_home "$2")"; shift 2 ;;
        --weights-dir) WEIGHTS_DIR="$(expand_home "$2")"; shift 2 ;;
        --mobilesam-repo) MOBILESAM_REPO="$(expand_home "$2")"; shift 2 ;;
        --zoo-dir) ZOO_DIR="$(expand_home "$2")"; shift 2 ;;
        --image) IMAGE="$(expand_home "$2")"; shift 2 ;;
        --force) FORCE=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; die "unknown argument: $1" ;;
    esac
done

CLASSES_FILE=${CLASSES_FILE:?--classes-file is required}
OUT_DIR=${OUT_DIR:-"$WORK/bundle"}
WEIGHTS_DIR=${WEIGHTS_DIR:-"$WORK/weights"}
MOBILESAM_REPO=${MOBILESAM_REPO:-"$WORK/MobileSAM"}
ZOO_DIR=${ZOO_DIR:-"$WORK/rknn-model-zoo"}
IMAGE=${IMAGE:-"$ZOO_DIR/examples/yolo_world/model/bus.jpg"}
ML_PYTHON="$WORK/venv-export/bin/python"
TK_PYTHON="$WORK/venv-toolkit/bin/python"
ONNX_DIR="$WORK/onnx"
RKNN_DIR="$WORK/rknn-clean"
ZOO_RKNN_DIR="$WORK/rknn-zoo"

# ── preflight ───────────────────────────────────────────────────────────────
[[ -f "$CLASSES_FILE" ]] || die "classes file not found: $CLASSES_FILE"
[[ -x "$ML_PYTHON" ]] || die "$ML_PYTHON missing — run prepare_aibox_npu_env.sh first (host side)"
[[ -x "$TK_PYTHON" ]] || die "$TK_PYTHON missing — run prepare_aibox_npu_env.sh first (host side)"
[[ -f "$WEIGHTS_DIR/yolov8s-worldv2.pt" ]] || die "YOLO-World checkpoint not found: $WEIGHTS_DIR/yolov8s-worldv2.pt"
[[ -f "$WEIGHTS_DIR/mobile_sam.pt" ]] || die "MobileSAM checkpoint not found: $WEIGHTS_DIR/mobile_sam.pt"
[[ -f "$ZOO_DIR/examples/clip/python/images/convert.py" ]] \
    || die "zoo checkout missing under $ZOO_DIR (airockchip/rknn_model_zoo, branch aibox-dualmap)"
[[ -f "$IMAGE" ]] || die "reference image not found: $IMAGE"
if [[ ! -d "$MOBILESAM_REPO" ]]; then
    info "cloning pinned li041/MobileSAM into $MOBILESAM_REPO"
    git clone --filter=blob:none https://github.com/li041/MobileSAM.git "$MOBILESAM_REPO"
fi
# The decoder export imports this checkout's working tree
# (convert_aibox_models.py sys.path-inserts it), so the pin must be checked
# out — not merely present in history — and the tracked tree clean.
# Untracked files stay allowed: repeated runs leave __pycache__ behind.
git -C "$MOBILESAM_REPO" checkout -q 0cd7b9d^{commit} \
    || die "cannot check out the pinned commit 0cd7b9d in $MOBILESAM_REPO (li041/MobileSAM)"
[[ -z "$(git -C "$MOBILESAM_REPO" status --porcelain --untracked-files=no)" ]] \
    || die "$MOBILESAM_REPO has uncommitted changes; the decoder export needs a clean tree at 0cd7b9d"
mkdir -p "$ONNX_DIR" "$RKNN_DIR" "$OUT_DIR"

# run <ml|tk|py> — which interpreter a stage runs under: export stages need
# the ML venv (torch/ultralytics), build stages the RKNN3 Toolkit venv, and
# deploy/download only stdlib.
run() {
    local kind="$1"; shift
    case "$kind" in
        ml) "$ML_PYTHON" "$@" ;;
        tk) "$TK_PYTHON" "$@" ;;
        py) python3 "$@" ;;
    esac
}

# ── 1. zoo CLIP graph (class-independent; reused unless --force) ────────────
if [[ -f "$ZOO_RKNN_DIR/clip_image.rknn" && "$FORCE" == 0 ]]; then
    info "zoo clip_image: reusing $ZOO_RKNN_DIR/clip_image.rknn"
else
    # fetch_zoo's global flags precede the subcommand (argparse convention).
    run py "$HERE/fetch_zoo_aibox_models.py" --work-dir "$WORK" \
        --zoo-dir "$ZOO_DIR" download
    run ml "$HERE/fetch_zoo_aibox_models.py" --work-dir "$WORK" \
        --zoo-dir "$ZOO_DIR" export --image "$IMAGE"
    run tk "$HERE/fetch_zoo_aibox_models.py" --work-dir "$WORK" \
        --zoo-dir "$ZOO_DIR" --toolkit-python "$TK_PYTHON" verify --image "$IMAGE"
fi

# ── 2. self-exported graphs (export in the ML venv, build in the toolkit) ──
# yoloworld carries the vocabulary, so it rebuilds every run; the two
# MobileSAM graphs do not depend on it and are reused when present.
export_convert() {
    local model="$1"; shift
    run ml "$HERE/convert_aibox_models.py" export "$model" \
        --weights-dir "$WEIGHTS_DIR" --out-dir "$ONNX_DIR" --image "$IMAGE" "$@"
}
build_convert() {
    local model="$1" onnx="$2"; shift 2
    run tk "$HERE/convert_aibox_models.py" build "$model" \
        --onnx "$onnx" --out-dir "$RKNN_DIR" --image "$IMAGE" \
        --no-quant "$@"
}

info "exporting yoloworld (classes baked from $CLASSES_FILE)"
export_convert yoloworld --classes-file "$CLASSES_FILE"
build_convert yoloworld "$ONNX_DIR/yoloworld.onnx"

for model in mobilesam mobilesam_decoder; do
    if [[ -f "$RKNN_DIR/$model.rknn" && "$FORCE" == 0 ]]; then
        info "$model: reusing $RKNN_DIR/$model.rknn"
    else
        info "exporting + building $model"
        onnx="$ONNX_DIR/${model}.onnx"
        [[ "$model" == mobilesam ]] && onnx="$ONNX_DIR/mobilesam_encoder.onnx"
        if [[ "$model" == mobilesam_decoder ]]; then
            export_convert "$model" --mobilesam-repo "$MOBILESAM_REPO"
        else
            export_convert "$model"
        fi
        build_convert "$model" "$onnx"
    fi
done

# ── 3. deploy: assemble the bundle + checksums ──────────────────────────────
STAGING="$WORK/bundle-staging"
rm -rf "$STAGING"
mkdir -p "$STAGING"
for f in clip_image.rknn clip_image.weight; do
    cp "$ZOO_RKNN_DIR/$f" "$STAGING/$f"
done
for f in yoloworld mobilesam mobilesam_decoder; do
    cp "$RKNN_DIR/$f.rknn" "$STAGING/$f.rknn"
    cp "$RKNN_DIR/$f.weight" "$STAGING/$f.weight"
done
run py "$HERE/convert_aibox_models.py" deploy \
    --rknn-dir "$STAGING" --classes-file "$CLASSES_FILE" --out-dir "$OUT_DIR"

(
    cd "$OUT_DIR"
    files=(yoloworld.rknn yoloworld.weight mobilesam.rknn mobilesam.weight
           mobilesam_decoder.rknn mobilesam_decoder.weight
           clip_image.rknn clip_image.weight npu_meta.json classes.txt)
    for f in "${files[@]}"; do
        [[ -f "$f" ]] || { printf 'missing bundle file: %s\n' "$f" >&2; exit 1; }
    done
    sha256sum "${files[@]}" > checksums.txt
)

info "bundle ready: $OUT_DIR ($(wc -l < "$OUT_DIR/classes.txt") classes)"
info "next: board numeric check — test_aibox_models.sh $RKNN_DIR $ZOO_RKNN_DIR"
info "next: upload the bundle files to the aibox-npu-bundle release by hand"
