#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Resolve DeepSeek's Responses entry from the catalog and call it.

Run with the package importable:

    PYTHONPATH=pylib/robonix-api python3 pylib/robonix-api/examples/llm_deepseek_smoke.py

Set DEEPSEEK_API_KEY first. This is a manual smoke test, not a unit test: it
proves the resolve-then-connect path against the real provider, using the
same shared protocol client as the services.
"""
from __future__ import annotations

import asyncio
import base64
import struct
import sys
import zlib
from pathlib import Path

from robonix_api.llm import (
    CompletionRequest,
    Image,
    ModelCatalog,
    Requirements,
    api_key_for,
    complete,
)

ROOT = Path(__file__).resolve().parent.parent


def _png(width: int, height: int, rgb: tuple[int, int, int]) -> bytes:
    """A solid-colour PNG with no third-party image dependency."""
    raw = b"".join(b"\x00" + bytes(rgb) * width for _ in range(height))

    def chunk(kind: bytes, payload: bytes) -> bytes:
        body = struct.pack(">I", len(payload)) + kind + payload
        return body + struct.pack(">I", zlib.crc32(kind + payload) & 0xFFFFFFFF)

    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(raw, 9))
        + chunk(b"IEND", b"")
    )


def main() -> int:
    catalog = ModelCatalog.load(ROOT / "robonix_api" / "llm" / "catalog.example.yaml")
    targets = catalog.resolve(
        Requirements(features=("vision", "tools"), protocol="openai-responses"),
    )
    if not targets:
        print("no catalog model satisfies vision+tools via openai-responses", file=sys.stderr)
        return 1
    target = targets[0]
    print(
        f"resolved: {target.id} ({target.base_url}, model={target.model}, "
        f"protocol={target.protocol})"
    )

    key = api_key_for(target)
    if target.api_key_env is not None and not key:
        print(
            f"{target.api_key_env} is not set; the resolver worked but the "
            "call needs a provider key",
            file=sys.stderr,
        )
        return 0

    image = base64.b64encode(_png(64, 64, (220, 20, 20))).decode("ascii")
    try:
        completion = asyncio.run(
            complete(
                target,
                CompletionRequest(
                    prompt="What color is this image? One word.",
                    images=(Image(image, "image/png"),),
                    max_output_tokens=256,
                    timeout=60.0,
                ),
                consumer="llm-example",
                operation="deepseek-smoke",
                api_key=key,
            )
        )
    except Exception as error:  # noqa: BLE001 - manual smoke test prints the cause
        print(f"provider call failed: {type(error).__name__}: {error}", file=sys.stderr)
        return 1
    print("answer:", completion.text.strip())
    print("usage:", completion.raw.get("usage"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
