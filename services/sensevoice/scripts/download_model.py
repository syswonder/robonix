# SPDX-License-Identifier: MulanPSL-2.0
"""Download the verified SenseVoice-small model with bounded timeouts.

Tries Hugging Face first (fast on CI), then ModelScope (fast in mainland
China), then hf-mirror. Each transfer has connect/speed/time limits so a
slow mirror fails over instead of hanging the package build.
"""
from __future__ import annotations

import hashlib
import os
from pathlib import Path
import subprocess
import sys

FILES = [
    ("am.mvn", "29b3c740a2c0cfc6b308126d31d7f265fa2be74f3bb095cd2f143ea970896ae5"),
    ("chn_jpn_yue_eng_ko_spectok.bpe.model", "aa87f86064c3730d799ddf7af3c04659151102cba548bce325cf06ba4da4e6a8"),
    ("config.yaml", "f71e239ba36705564b5bf2d2ffd07eece07b8e3f2bbf6d2c99d8df856339ac19"),
    ("configuration.json", "02810a7f8e9e8aee10370a265f7e799728ce25b4c00cdbf4602b303ee395a38e"),
    ("model.pt", "833ca2dcfdf8ec91bd4f31cfac36d6124e0c459074d5e909aec9cabe6204a3ea"),
    ("tokens.json",
     "a2594fc1474e78973149cba8cd1f603ebed8c39c7decb470631f66e70ce58e97"),
]

SOURCES = [
    (os.environ.get("HF_ENDPOINT", "https://huggingface.co").rstrip("/")
     + "/FunAudioLLM/SenseVoiceSmall/resolve/main/{file}"),
    "https://modelscope.cn/models/iic/SenseVoiceSmall/resolve/master/{file}",
    "https://hf-mirror.com/FunAudioLLM/SenseVoiceSmall/resolve/main/{file}",
]


def checksum(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def fetch(destination: Path, name: str, expected: str, source_order: list[int]) -> int:
    target = destination / name
    if target.is_file() and checksum(target) == expected:
        return source_order[0]
    pending = destination / f".{name}.part"
    for position, index in enumerate(source_order):
        url = SOURCES[index].format(file=name)
        print(f"[sensevoice/build] downloading {name} from {url}", flush=True)
        try:
            subprocess.run(
                [
                    "curl", "-fL", "--retry", "1", "--connect-timeout", "10",
                    "--max-time", "600", "--speed-limit", "262144",
                    "--speed-time", "30", "-sS", "-o", str(pending), url,
                ],
                check=True,
                timeout=620,
            )
            if checksum(pending) != expected:
                raise ValueError("checksum mismatch")
            pending.replace(target)
            return index
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            detail = str(error) if isinstance(error, ValueError) else type(error).__name__
            print(f"[sensevoice/build] {name}: {detail}; trying next source", flush=True)
            pending.unlink(missing_ok=True)
    raise RuntimeError(f"Could not download verified SenseVoice file: {name}")


def main(destination: Path) -> None:
    destination.mkdir(parents=True, exist_ok=True)
    order = list(range(len(SOURCES)))
    for name, expected in FILES:
        position = fetch(destination, name, expected, order)
        if position != order[0]:
            order.remove(position)
            order.insert(0, position)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
