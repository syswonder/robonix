# SPDX-License-Identifier: MulanPSL-2.0
"""Which map scene is bound to.

Mapping's latched lifecycle broadcast wins; the manifest's map_id, then
SCENE_MAP_ID, then "default" cover a mapping that is not up yet or does not
broadcast. `generation` is mapping's map-frame epoch; the watcher in
service.py flushes derived objects when it changes.
"""
from __future__ import annotations

import re
import threading
from dataclasses import dataclass
from typing import Optional

# Every map_id-partitioned store keys on this one rule. Unsafe in a directory
# name or URL segment: control characters, path separators and the set
# Windows reserves. Non-ASCII names are legal.
_MAP_ID_UNSAFE = re.compile(r'[\x00-\x1f\x7f/\\:*?"<>|]')


def sanitize_map_id(raw: Optional[str]) -> str:
    """A map id safe as a directory name and URL segment; all-dot names
    become "default" because "." and ".." name existing directories."""
    cleaned = _MAP_ID_UNSAFE.sub("_", (raw or "").strip())
    # Some filesystems drop trailing dots/spaces. A leading dot stays: it is
    # how the reserved `.live*` partitions are recognised.
    cleaned = cleaned.rstrip(". ")
    if not cleaned or set(cleaned) <= {"."}:
        return "default"
    return cleaned[:120]


@dataclass(frozen=True)
class MapBinding:
    """The resolved binding and where it came from."""
    map_id: str
    source: str                      # "lifecycle" | "config" | "env" | "default"
    mode: str = ""                   # only set when source == "lifecycle"
    generation: Optional[int] = None  # only set when source == "lifecycle"


def choose_map_binding(
    broadcast: Optional[dict],
    config_map_id: object,
    env_map_id: Optional[str],
) -> MapBinding:
    """broadcast > config.map_id > SCENE_MAP_ID > "default". A broadcast with
    an empty map_id (mapping runs without a named map) counts as none."""
    if broadcast and str(broadcast.get("map_id") or ""):
        return MapBinding(
            map_id=str(broadcast["map_id"]),
            source="lifecycle",
            mode=str(broadcast.get("mode") or ""),
            generation=int(broadcast.get("generation") or 0),
        )
    if config_map_id:
        return MapBinding(map_id=str(config_map_id), source="config")
    if env_map_id:
        return MapBinding(map_id=str(env_map_id), source="env")
    return MapBinding(map_id="default", source="default")


def read_latched_lifecycle(channel, timeout_s: float) -> Optional[dict]:
    """Read the first latched map lifecycle message from an open Channel."""
    ready = threading.Event()
    sample = None

    def receive(msg):
        nonlocal sample
        if not ready.is_set():
            sample = {
                "map_id": str(msg.map_id),
                "mode": str(msg.mode),
                "generation": int(msg.generation),
            }
            ready.set()

    channel.subscribe(receive, qos="latched")
    return sample if ready.wait(timeout_s) else None
