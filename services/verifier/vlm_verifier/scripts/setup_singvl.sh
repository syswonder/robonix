#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Optional setup. Never invoked by the remote verifier.
set -euo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
py="$PWD/rbnx-build/venv/bin/python"
build="$PWD/rbnx-build/singvl"
optimization=auto
if [[ ${1:-} == --optimization ]]; then
    optimization=${2:?Expected auto, none or orin}
    shift 2
fi
[[ $# -le 1 ]] || { echo "Usage: setup_singvl.sh [--optimization auto|none|orin] [model_directory]" >&2; exit 1; }
model="${1:-$HOME/.cache/robonix/singvl-s1-4b}"
[[ -x "$py" ]] || { echo "Run bash scripts/build.sh first" >&2; exit 1; }
[[ "$model" = /* ]] || { echo "Expected absolute model directory" >&2; exit 1; }
target=$("$py" - "$optimization" <<'PY'
import sys
import torchvision
from vlm_verifier.singvl.inference import SetupError, orin_candidate

try:
    print("orin" if orin_candidate(sys.argv[1]) else "none")
except SetupError as exc:
    raise SystemExit(str(exc))
PY
)
mkdir -p "$build"
version=$("$py" -c 'from vlm_verifier.singvl.inference import TRANSFORMERS_VERSION; print(TRANSFORMERS_VERSION)')
if ! PYTHONPATH="$build/deps" "$py" -c 'import sys, transformers; from transformers import Qwen3_5ForConditionalGeneration; sys.exit(transformers.__version__ != sys.argv[1])' "$version" 2>/dev/null; then
    uv pip install --python "$py" --target "$build/deps" "transformers==$version"
fi
if [[ "$target" == orin ]]; then
    nvcc="${CUDA_HOME:-/usr/local/cuda}/bin/nvcc"
    if [[ -x "$nvcc" ]] && "$nvcc" -O3 -arch=sm_87 --shared -Xcompiler -fPIC \
            vlm_verifier/singvl/delta.cu -o "$build/delta.so.new"; then
        mv "$build/delta.so.new" "$build/delta.so"
    elif [[ "$optimization" == orin ]]; then
        echo "Cannot build Orin kernels. Check CUDA_HOME and nvcc." >&2
        exit 1
    else
        echo "Orin build skipped or failed. Auto will use existing kernels if available." >&2
    fi
fi
PYTHONPATH="$build/deps" "$py" - "$model" "$#" "$optimization" <<'PY'
import hashlib
import sys
from pathlib import Path

model = Path(sys.argv[1])
files = {
    "model-00001-of-00002.safetensors": "a4c9af54242dd89feb5ebbaa177a10986c9ac4296f4911adb638bebb8c6f8d78",
    "model-00002-of-00002.safetensors": "578ea1fd72471be79994d42d5e1bba68bbc382fec8743e7ebf5626036324dd50",
}
required = [*files, "inference/model.py", "config.json", "model.safetensors.index.json",
            "processor_config.json", "tokenizer.json", "tokenizer_config.json", "chat_template.jinja"]
if not all((model / name).is_file() for name in required):
    if sys.argv[2] != "0":
        raise SystemExit("Incomplete local SingVL snapshot. Check the supplied directory.")
    from huggingface_hub import snapshot_download

    snapshot_download("inclusionAI/SingVL_S1_4B", local_dir=model,
                      revision="c0846efa6a53bd21537f0f78e262dadcdabf39f7",
                      allow_patterns=required + ["generation_config.json"])
for name, expected in files.items():
    sha = hashlib.sha256()
    with (model / name).open("rb") as source:
        for chunk in iter(lambda: source.read(8 << 20), b""):
            sha.update(chunk)
    if sha.hexdigest() != expected:
        raise SystemExit(f"Unexpected SingVL weight digest: {name}")

from vlm_verifier.singvl.inference import SingVL

engine = SingVL(model, sys.argv[3])
engine.close()
print(f"SingVL warmup passed (optimization={engine.optimization})")
PY
