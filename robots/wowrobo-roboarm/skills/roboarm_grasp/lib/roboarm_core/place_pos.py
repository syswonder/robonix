

from __future__ import annotations

import copy
from typing import Any

from roboarm_core.config import LANGUAGE, get_config_value


def _resolve_pos_refs(
    pos_template: list[Any],
    *,
    target_x: float,
    target_y: float,
) -> list[float]:
    resolved = copy.deepcopy(pos_template)
    for index, ref in enumerate(resolved):
        if ref == "x":
            resolved[index] = target_x
        elif ref == "-x":
            resolved[index] = -target_x
        elif ref == "y":
            resolved[index] = target_y
        elif ref == "-y":
            resolved[index] = -target_y
        else:
            resolved[index] = float(ref)
    return [float(value) for value in resolved]


def _find_place_template(class_name: str, place_pos: dict[str, Any]) -> list[Any] | None:
    class_data = place_pos.get(class_name)
    if class_data is not None and "pos" in class_data:
        return class_data["pos"]

    lower_name = class_name.lower()
    for block_name, pos_data in place_pos.items():
        if block_name.startswith("_"):
            continue
        if block_name.lower() in lower_name:
            return pos_data.get("pos")
        for keyword in pos_data.get("keywords", []):
            if str(keyword).lower() in lower_name:
                return pos_data.get("pos")
    return None


def apply_instruction_x_sign(pos: list[float], instruction: str) -> list[float]:

    if not instruction or len(pos) < 1:
        return pos
    has_left = LANGUAGE["left"] in instruction or "left" in instruction
    has_right = LANGUAGE["right"] in instruction or "right" in instruction
    if has_left and not has_right:
        pos[0] = -abs(pos[0])
    elif has_right and not has_left:
        pos[0] = abs(pos[0])
    return pos


def resolve_place_pos(
    *,
    instruction: str = "",
    class_name: str = "",
    place_pos: dict[str, Any] | None = None,
    target_x: float = 0.0,
    target_y: float = 0.0,
) -> list[float]:

    if place_pos is None:
        place_pos = get_config_value("place_pos", default={}, raise_if_missing=False)

    template: list[Any] | None = None
    place_instruction = instruction.strip()
    resolved_class_name = class_name.strip()
    if place_instruction:
        template = _find_place_template(place_instruction, place_pos)
    if template is None and resolved_class_name:
        template = _find_place_template(resolved_class_name, place_pos)
    if template is None:
        default = get_config_value(
            "default_place_pos", default=[0.1, 0.1], raise_if_missing=False
        )
        template = default if default else [0.1, 0.1]

    resolved = _resolve_pos_refs(template, target_x=target_x, target_y=target_y)
    return apply_instruction_x_sign(resolved, place_instruction or instruction)
