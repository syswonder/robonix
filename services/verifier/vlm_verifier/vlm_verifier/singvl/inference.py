# SPDX-License-Identifier: MulanPSL-2.0
"""Single-worker, offline SingVL inference with optional Jetson Orin kernels."""
import asyncio
import gc
import hashlib
import io
import logging
import os
import sys
import threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from PIL import Image

MAX_CAMERAS = 2
TRANSFORMERS_VERSION = "5.13.1"
BUILD = Path(__file__).resolve().parents[2] / "rbnx-build/singvl"
DEFAULT_MODEL = Path.home() / ".cache/robonix/singvl-s1-4b"
READER_SHA256 = "b08a6287081282065b8b909a4f7baffe37a5d268d57f513f219220dd43c951b2"


def prepare_inputs(payload):
    """Replace image positions in place, preserving camera labels and phase order."""
    parts, images = [], []
    for part in payload["state"]:
        if isinstance(part, str):
            if "<image>" in part:
                raise ValueError("reserved image marker in action context")
            parts.append(part)
            continue
        if len(images) == 2 * MAX_CAMERAS:
            raise ValueError("SingVL supports at most two cameras with before/after frames")
        with Image.open(io.BytesIO(part), formats=["JPEG"]) as frame:
            images.append(frame.convert("RGB"))
        parts.append("<image>")
    if not images or len(images) % 2:
        raise ValueError("SingVL requires one or two pairs of images")
    return "\n".join(parts) + "\n", payload["questions"], images


class SetupError(RuntimeError):
    """Configuration errors safe to report to the verifier caller."""


def orin_candidate(optimization):
    import torch

    if optimization not in ("auto", "none", "orin"):
        raise SetupError("Expected optimization auto, none or orin")
    if (not torch.version.cuda or not torch.cuda.is_available()
            or not torch.cuda.is_bf16_supported(including_emulation=False)):
        raise SetupError("Local Jev requires CUDA PyTorch and a BF16-capable NVIDIA GPU")
    if optimization == "none":
        return False
    orin = torch.cuda.get_device_capability() == (8, 7)
    if optimization == "orin" and not orin:
        raise SetupError("vlm.optimization orin requires Jetson Orin (sm_87)")
    return orin


def load_model(directory, optimization):
    if not directory.is_dir():
        raise ValueError("SingVL model directory missing. Check vlm.model_path")
    # Only the upstream reader pinned by setup is allowed to execute.
    reader = directory / "inference/model.py"
    source = reader.read_bytes()
    if hashlib.sha256(source).hexdigest() != READER_SHA256:
        raise ValueError("Unexpected SingVL reader. Use the revision in scripts/setup_singvl.sh")
    deps = str(BUILD / "deps")
    if deps not in sys.path:
        sys.path.insert(0, deps)
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["HF_HUB_DISABLE_PROGRESS_BARS"] = "1"
    import torch
    import transformers

    use_orin = orin_candidate(optimization)
    if transformers.__version__ != TRANSFORMERS_VERSION:
        raise SetupError(f"SingVL requires transformers {TRANSFORMERS_VERSION}. Run scripts/setup_singvl.sh")
    if use_orin:
        try:
            from . import fast, graphs
        except (ImportError, OSError, AttributeError) as exc:
            if optimization == "orin":
                raise SetupError("Orin kernels unavailable. Run scripts/setup_singvl.sh --optimization orin") from exc
            logging.getLogger(__name__).warning("Orin kernels unavailable, using native PyTorch")
            use_orin = False

    # Execute only the verified bytes. Import machinery could select cached bytecode.
    namespace = {"__name__": "singvl_reader", "__file__": str(reader)}
    exec(compile(source, str(reader), "exec"), namespace)
    model = namespace["SingVLS1"](str(directory), image_max_pixels=640 * 480)
    if use_orin:
        fast.patch(model)
    # Warm up before installing graphs so both slots remain available for real requests.
    with Image.new("RGB", (640, 480)) as frame:
        model.predict("<image>\n<image>\n", {
            "result": {"type": "choice", "instructions": "Compare the two images.",
                       "criteria": {"same": "Identical", "different": "Different"}}
        }, [frame, frame])
    torch.cuda.synchronize()
    if use_orin:
        graphs.install(model)
    return model, "orin" if use_orin else "none"


class SingVL:
    """One worker owns the mutable graph buffers, including after asyncio cancellation."""

    def __init__(self, model_path, optimization="auto"):
        self.slots = threading.BoundedSemaphore(2)
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="singvl")
        directory = Path(model_path) if model_path else DEFAULT_MODEL
        try:
            self.model, self.optimization = self.worker.submit(load_model, directory, optimization).result()
        except Exception as exc:
            self.worker.shutdown()
            if isinstance(exc, SetupError):
                raise
            raise RuntimeError(
                f"SingVL initialization failed ({type(exc).__name__}). "
                "Check vlm.model_path and run scripts/setup_singvl.sh"
            ) from exc

    def _predict(self, payload):
        answer, _ = self.model.predict(*prepare_inputs(payload))
        return answer

    async def predict(self, payload):
        if not self.slots.acquire(blocking=False):
            raise RuntimeError("SingVL worker is busy")
        try:
            future = self.worker.submit(self._predict, payload)
        except RuntimeError:
            self.slots.release()
            raise
        # A timeout cancels the waiter, but cannot interrupt an active CUDA kernel.
        future.add_done_callback(lambda _: self.slots.release())
        return await asyncio.shield(asyncio.wrap_future(future))

    def close(self):
        self.worker.shutdown(wait=True, cancel_futures=True)
        self.model = None
        # The graph replay closure retains the model until cyclic GC runs.
        gc.collect()
        import torch

        torch.cuda.empty_cache()
