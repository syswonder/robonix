# SPDX-License-Identifier: MulanPSL-2.0
"""Replay labelled red-block grasps through the verifier's real model adapters."""
import argparse
import asyncio
import json
import os
from pathlib import Path
import time

from PIL import Image

from vlm_verifier import vlm


EXPECTED = {"correct": "success", "empty": "failure", "wrong": "failure", "occluded": "uncertain"}
TARGET = {
    "target_contract_id": "robonix/skill/pick/pick",
    "target_provider_id": "pick",
    "target_description": "Pick up the red block.",
    "target_args": {"object_name": "red block"},
    "target_output": {"success": True},
}


def config(mode):
    prefix = mode.upper()
    url = "JEV_URL" if mode == "jev" else "VLM_BASE_URL"
    return vlm.VlmConfig.parse({
        "mode": mode, "base_url": os.environ[url],
        "model": os.environ[f"{prefix}_MODEL"], "api_key": os.environ[f"{prefix}_API_KEY"],
    })


def frames(directory):
    images = {}
    for name in ("before", *EXPECTED):
        path = directory / f"{name}.jpg"
        with Image.open(path, formats=["JPEG"]) as image:
            image.load()
        images[name] = {"front": path.read_bytes()}
    return images


async def evaluate(model, before, after):
    try:
        verdict = await asyncio.wait_for(vlm.judge(model, TARGET, before, after), timeout=40)
    except vlm.InsufficientEvidence:
        return "uncertain"
    except asyncio.TimeoutError:
        return "timeout"
    except (RuntimeError, ValueError):
        return "unavailable"
    return "success" if verdict["passed"] else "failure"


async def replay(models, images):
    mismatches = 0
    for name, expected in EXPECTED.items():
        for model in models:
            start = time.monotonic()
            actual = await evaluate(model, images["before"], images[name])
            elapsed = round((time.monotonic() - start) * 1000)
            mismatches += actual != expected
            print(json.dumps({
                "mode": model.mode, "model": model.model, "case": name,
                "expected": expected, "actual": actual, "latency_ms": elapsed,
            }), flush=True)
    return int(mismatches > 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--mode", required=True, choices=["jev", "vlm", "both"])
    args = parser.parse_args()
    modes = ("jev", "vlm") if args.mode == "both" else (args.mode,)
    try:
        models = [config(mode) for mode in modes]
        images = frames(args.directory)
    except (KeyError, ValueError, OSError) as error:
        parser.error(str(error))
    raise SystemExit(asyncio.run(replay(models, images)))
