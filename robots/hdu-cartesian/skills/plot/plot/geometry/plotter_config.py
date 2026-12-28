# SPDX-License-Identifier: MIT
"""Read drawable area + pen heights from ``config/plotter.yaml``.

The primitive ``hdu_cass_plc`` no longer exposes a geometry contract: its
``workcell.yaml`` only carries the PLC target and the Cartesian workspace
box. Pen heights and the drawable paper rectangle live in the deployment
repository's ``config/plotter.yaml`` (template: ``config/plotter.example.yaml``):

    drawable:
      x: [0.0, 180.0]
      y: [0.0, 150.0]
    pen:
      z_up: -46.0
      z_down: -50.0

Lookup order (same idea as the primitive's ``workcell_file``):

  1. absolute path
  2. ``$ROBONIX_WORKSPACE/config/plotter.yaml`` when set
  3. deployment root (walk up from package root until a directory with
     ``robonix_manifest*.yaml``) / ``config/plotter.yaml``
  4. ``$RBNX_INVOCATION_CWD/config/plotter.yaml``
  5. process cwd / ``config/plotter.yaml``
  6. package root / ``config/plotter.yaml`` (offline development / tests)

The file is read once on skill activation. A missing or malformed file is
reported as :class:`PlotterConfigError`; callers log it and fall back to a
usable `workspace` mapping from the skill config if present, otherwise to the
all-zero workspace (fail-closed).
"""
from __future__ import annotations

import glob
import math
import os
from dataclasses import dataclass
from pathlib import Path

DEFAULT_FILE = "config/plotter.yaml"


class PlotterConfigError(ValueError):
    """config/plotter.yaml is missing or malformed."""


@dataclass(frozen=True)
class PlotterGeometry:
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_up: float
    z_down: float


def _package_root() -> Path:
    # <skill>/geometry/plotter_config.py -> package root
    return Path(__file__).resolve().parents[2]


def _deploy_root(start: Path) -> Path | None:
    cur = start.resolve()
    for parent in (cur, *cur.parents):
        if any(parent.glob("robonix_manifest*.yaml")):
            return parent
    return None


def candidates(raw: str = DEFAULT_FILE) -> list[str]:
    path = os.path.expanduser(raw)
    if os.path.isabs(path):
        return [path]
    out: list[str] = []
    workspace = os.environ.get("ROBONIX_WORKSPACE", "").strip()
    if workspace:
        out.append(os.path.join(os.path.expanduser(workspace), path))
    root = _deploy_root(_package_root())
    if root is not None:
        out.append(str(root / path))
    inv = os.environ.get("RBNX_INVOCATION_CWD", "").strip()
    if inv:
        out.append(os.path.join(inv, path))
    out.append(os.path.join(os.getcwd(), path))
    out.append(str(_package_root() / path))
    seen: list[str] = []
    for item in out:
        if item not in seen:
            seen.append(item)
    return seen


def find_file(raw: str = DEFAULT_FILE) -> str | None:
    for path in candidates(raw):
        if os.path.isfile(path):
            return path
    return None


def _num(value, name: str) -> float:
    try:
        val = float(value)
    except (TypeError, ValueError) as exc:
        raise PlotterConfigError(f"{name} must be a number, got {value!r}") from exc
    if not math.isfinite(val):
        raise PlotterConfigError(f"{name} must be finite, got {value!r}")
    return val


def _pair(mapping: dict, key: str, axis: str) -> tuple[float, float]:
    raw = mapping.get(key)
    if not isinstance(raw, (list, tuple)) or len(raw) != 2:
        raise PlotterConfigError(
            f"drawable.{key} must be a two-element [min, max] list, got {raw!r}"
        )
    lo = _num(raw[0], f"drawable.{key}[0]")
    hi = _num(raw[1], f"drawable.{key}[1]")
    if hi <= lo:
        raise PlotterConfigError(
            f"drawable.{key} max ({hi}) must be > min ({lo}) [{axis}]"
        )
    return lo, hi


def parse(data: dict, source: str = "<inline>") -> PlotterGeometry:
    if not isinstance(data, dict):
        raise PlotterConfigError(f"{source}: expected a YAML mapping")
    drawable = data.get("drawable")
    pen = data.get("pen")
    if not isinstance(drawable, dict):
        raise PlotterConfigError(f"{source}: missing 'drawable' section")
    if not isinstance(pen, dict):
        raise PlotterConfigError(f"{source}: missing 'pen' section")
    x_min, x_max = _pair(drawable, "x", "x")
    y_min, y_max = _pair(drawable, "y", "y")
    if "z_up" not in pen or "z_down" not in pen:
        raise PlotterConfigError(f"{source}: pen needs both z_up and z_down")
    z_up = _num(pen.get("z_up"), "pen.z_up")
    z_down = _num(pen.get("z_down"), "pen.z_down")
    if z_up <= z_down:
        raise PlotterConfigError(
            f"{source}: pen.z_up ({z_up}) must be greater than pen.z_down ({z_down})"
        )
    return PlotterGeometry(
        x_min=x_min, x_max=x_max, y_min=y_min, y_max=y_max,
        z_up=z_up, z_down=z_down,
    )


def load_file(path: str) -> PlotterGeometry:
    import yaml  # declared in pyproject.toml (pyyaml>=6)

    try:
        with open(path, "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
    except OSError as exc:
        raise PlotterConfigError(f"cannot read {path}: {exc}") from exc
    except Exception as exc:  # noqa: BLE001 - malformed YAML
        raise PlotterConfigError(f"cannot parse {path}: {exc}") from exc
    return parse(data or {}, source=path)


def load(raw: str = DEFAULT_FILE) -> tuple[PlotterGeometry, str]:
    path = find_file(raw)
    if path is None:
        raise PlotterConfigError(
            f"plotter geometry file {raw!r} not found (searched: "
            + ", ".join(candidates(raw))
            + "); copy config/plotter.example.yaml to config/plotter.yaml"
        )
    return load_file(path), path
