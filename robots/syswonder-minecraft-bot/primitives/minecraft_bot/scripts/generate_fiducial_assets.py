#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Generate 128x128 ArUco DICT_5X5_100 textures, models, blockstate, and loot table
for robonix_minecraft:fiducial_marker (IDs 0..31).

Each 128x128 texture places a crisp 98x98 ArUco 5x5 marker (14 px per grid cell)
centered inside a 15 px matte-white quiet zone so the black marker border occupies
98/128 = 0.765625 m on a 1.0 m Minecraft block face.
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

MARKER_COUNT = 32
TEX_SIZE = 128
INNER_SIZE = 98  # 7 cells * 14 px/cell -> 98/128 = 0.765625 m on a 1.0 m block
PAD = (TEX_SIZE - INNER_SIZE) // 2  # 15 px quiet zone on every side

RES_ROOT = Path(__file__).resolve().parents[1] / "src" / "main" / "resources"
ASSETS = RES_ROOT / "assets" / "robonix_minecraft"
DATA = RES_ROOT / "data" / "robonix_minecraft"


def main() -> None:
    tex_dir = ASSETS / "textures" / "block"
    model_block_dir = ASSETS / "models" / "block"
    model_item_dir = ASSETS / "models" / "item"
    bs_dir = ASSETS / "blockstates"
    loot_dir = DATA / "loot_tables" / "blocks"
    for directory in (tex_dir, model_block_dir, model_item_dir, bs_dir, loot_dir):
        directory.mkdir(parents=True, exist_ok=True)

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    variants: dict[str, dict[str, object]] = {}
    facing_rot = {"north": 0, "east": 90, "south": 180, "west": 270}

    for mid in range(MARKER_COUNT):
        raw_grid = cv2.aruco.generateImageMarker(aruco_dict, mid, 7)
        inner = cv2.resize(raw_grid, (INNER_SIZE, INNER_SIZE), interpolation=cv2.INTER_NEAREST)
        canvas = np.full((TEX_SIZE, TEX_SIZE), 248, dtype=np.uint8)
        canvas[PAD:PAD + INNER_SIZE, PAD:PAD + INNER_SIZE] = inner
        cv2.imwrite(str(tex_dir / f"fiducial_{mid}.png"), canvas)

        model_json = {
            "parent": "minecraft:block/block",
            "textures": {
                "front": f"robonix_minecraft:block/fiducial_{mid}",
                "particle": f"robonix_minecraft:block/fiducial_{mid}",
                "side": "minecraft:block/smooth_stone",
            },
            "elements": [
                {
                    "from": [0, 0, 15],
                    "to": [16, 16, 16],
                    "faces": {
                        "north": {"uv": [0, 0, 16, 16], "texture": "#front"},
                        "south": {"uv": [0, 0, 16, 16], "texture": "#side"},
                        "east": {"uv": [0, 0, 1, 16], "texture": "#side"},
                        "west": {"uv": [0, 0, 1, 16], "texture": "#side"},
                        "up": {"uv": [0, 0, 16, 1], "texture": "#side"},
                        "down": {"uv": [0, 0, 16, 1], "texture": "#side"},
                    },
                }
            ],
        }
        (model_block_dir / f"fiducial_marker_{mid}.json").write_text(
            json.dumps(model_json, indent=2) + "\n", encoding="utf-8"
        )

        for facing, y_rot in facing_rot.items():
            entry: dict[str, object] = {"model": f"robonix_minecraft:block/fiducial_marker_{mid}"}
            if y_rot:
                entry["y"] = y_rot
            variants[f"facing={facing},marker_id={mid}"] = entry

    (bs_dir / "fiducial_marker.json").write_text(
        json.dumps({"variants": variants}, indent=2) + "\n", encoding="utf-8"
    )
    (model_item_dir / "fiducial_marker.json").write_text(
        json.dumps({"parent": "robonix_minecraft:block/fiducial_marker_0"}, indent=2) + "\n",
        encoding="utf-8",
    )
    loot_json = {
        "type": "minecraft:block",
        "pools": [
            {
                "rolls": 1.0,
                "bonus_rolls": 0.0,
                "entries": [{"type": "minecraft:item", "name": "robonix_minecraft:fiducial_marker"}],
                "conditions": [{"condition": "minecraft:survives_explosion"}],
            }
        ],
    }
    (loot_dir / "fiducial_marker.json").write_text(
        json.dumps(loot_json, indent=2) + "\n", encoding="utf-8"
    )
    print(
        f"Generated {MARKER_COUNT} ArUco 5x5 marker textures/models "
        f"({TEX_SIZE}x{TEX_SIZE}, {INNER_SIZE}px inner = {INNER_SIZE / TEX_SIZE:.6f}m)"
    )


if __name__ == "__main__":
    main()
