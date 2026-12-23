"""Map services: live pose and mode, and an on-disk map library (spec 10).

Saved maps are opaque device blobs stored under ``map_dir/<map_id>/``; they
stay on the robot and are never part of the package. Calls that change the
live map or pose are refused while the robot moves (P5).
"""
from __future__ import annotations

import json
import os
import re
import shutil
import tempfile
import time
from pathlib import Path
from typing import Callable, Optional

from .backend import BackendError, ChassisBackend, Pose2D, finite, wrap_angle
from .config import Config

ARTIFACT = "map.bin"
META = "meta.json"
MODES = ("localization", "mapping")
_UNSAFE = re.compile(r"[^A-Za-z0-9_-]")


def sanitize_map_id(map_id: str) -> str:
    """P1: unsafe characters become '_', at most 64 characters; may be empty."""
    return _UNSAFE.sub("_", map_id or "")[:64]


class Mapping:
    def __init__(self, cfg: Config, backend: ChassisBackend,
                 moving: Callable[[], bool]) -> None:
        self._cfg = cfg
        self._backend = backend
        self._moving = moving
        self._root = Path(cfg.map_dir)

    # -- live state -------------------------------------------------------------
    def get_pose(self) -> dict:
        """P8."""
        out = {"ok": False, "x": 0.0, "y": 0.0, "theta": 0.0,
               "frame_id": self._cfg.map_frame, "detail": ""}
        try:
            pose = self._backend.map_pose()
        except BackendError as exc:
            return {**out, "detail": f"backend error: {exc}"}
        if pose is None:
            return {**out, "detail": "no map pose received yet"}
        return {**out, "ok": True, "x": pose.x, "y": pose.y, "theta": wrap_angle(pose.yaw)}

    def get_mode(self) -> dict:
        """P7."""
        try:
            mapping = self._backend.mapping_enabled()
        except BackendError as exc:
            return {"ok": False, "mode": "", "detail": f"backend error: {exc}"}
        return {"ok": True, "mode": "mapping" if mapping else "localization", "detail": ""}

    def switch_mode(self, mode: str) -> dict:
        """P5, P7."""
        if mode not in MODES:
            return _fail("mode must be mapping or localization")
        return self._write(lambda: self._backend.set_mapping(mode == "mapping"))

    def pose_estimate(self, x: float, y: float, theta: float,
                      cov_xy: float = 0.0, cov_theta: float = 0.0) -> dict:
        """P5, P9. Covariance 0 means the device default; others are not used."""
        if not finite(x, y, theta, cov_xy, cov_theta):
            return _fail("pose and covariances must be finite")
        if cov_xy < 0 or cov_theta < 0:
            return _fail("covariances must not be negative")
        return self._write(lambda: self._backend.set_pose(Pose2D(x, y, theta)))

    def reset_map(self) -> dict:
        """P5, P10."""
        return self._write(self._backend.clear_map)

    # -- library ----------------------------------------------------------------
    def save_map(self, map_id: str, note: str = "") -> dict:
        """P2: allowed while moving; replaces an existing map of the same id."""
        safe = sanitize_map_id(map_id)
        if not safe:
            return {"ok": False, "map_id": "", "detail": "map_id is empty after sanitizing"}
        try:
            blob = self._backend.get_map_bytes()
        except BackendError as exc:
            return {"ok": False, "map_id": safe, "detail": f"backend error: {exc}"}
        if not blob:
            return {"ok": False, "map_id": safe, "detail": "the device returned an empty map"}
        target = self._root / safe
        target.mkdir(parents=True, exist_ok=True)
        _atomic_write(target / ARTIFACT, blob)
        meta = {"note": note or "",
                "updated": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
        _atomic_write(target / META, json.dumps(meta, sort_keys=True).encode())
        return {"ok": True, "map_id": safe, "detail": ""}

    def load_map(self, map_id: str, mode: str = "", pose: Optional[tuple] = None) -> dict:
        """P5, P6."""
        mode = mode or "localization"
        if mode not in MODES:
            return _fail("mode must be localization or mapping")
        if pose is not None and (len(pose) != 3 or not finite(*pose)):
            return _fail("pose must be three finite numbers")
        safe = sanitize_map_id(map_id)
        artifact = self._root / safe / ARTIFACT
        if not safe or not artifact.is_file():
            return _fail(f"no saved map '{safe}'")
        blob = artifact.read_bytes()
        seed = Pose2D(*pose) if pose is not None else None

        def load() -> None:
            self._backend.set_map_bytes(blob, seed)
            self._backend.set_mapping(mode == "mapping")

        return self._write(load)

    def list_maps(self) -> dict:
        """P3."""
        entries = []
        if self._root.is_dir():
            for path in sorted(p for p in self._root.iterdir() if p.is_dir()):
                artifact = path / ARTIFACT
                size = artifact.stat().st_size if artifact.is_file() else 0
                meta = _read_meta(path / META)
                entries.append({"map_id": path.name, "has_spatial_artifact": size > 0,
                                "spatial_ok": size > 0, "artifact_size": size,
                                "has_preview": False, "updated": meta.get("updated", ""),
                                "meta": {"note": meta.get("note", "")}})
        return {"ok": True, "detail": "", "maps_json": json.dumps(entries)}

    def delete_map(self, map_id: str) -> dict:
        """P4: never touches the live map."""
        safe = sanitize_map_id(map_id)
        target = self._root / safe
        if not safe or not target.is_dir():
            return {"ok": False, "map_id": safe, "detail": f"no saved map '{safe}'"}
        shutil.rmtree(target)
        return {"ok": True, "map_id": safe, "detail": ""}

    # -- helpers ----------------------------------------------------------------
    def _write(self, action: Callable[[], None]) -> dict:
        if self._moving():
            return _fail("refused while the robot moves (move, twist_in or navigation)")
        try:
            action()
        except BackendError as exc:
            return _fail(f"backend error: {exc}")
        return {"ok": True, "detail": ""}


def _fail(detail: str) -> dict:
    return {"ok": False, "detail": detail}


def _atomic_write(path: Path, data: bytes) -> None:
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=".tmp-")
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(data)
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise


def _read_meta(path: Path) -> dict:
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}
