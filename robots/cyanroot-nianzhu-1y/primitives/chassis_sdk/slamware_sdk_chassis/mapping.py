"""Map service (spec section 10) and the on-disk store for saved maps."""

import json
import math
import os
import re
import shutil
import time
from pathlib import Path

MODES = ("mapping", "localization")
ID_MAX = 64
ARTIFACT = "map.bin"
META = "meta.json"


def sanitize(map_id):
    """P1."""
    return re.sub(r"[^A-Za-z0-9_-]", "_", str(map_id or ""))[:ID_MAX]


def wrap(angle):
    """Angle in (-pi, pi]."""
    angle = math.fmod(angle + math.pi, 2 * math.pi)
    if angle <= 0:
        angle += 2 * math.pi
    return angle - math.pi


class MapStore:
    """Saved maps: <root>/<map_id>/map.bin plus meta.json."""

    def __init__(self, root):
        self.root = Path(root).expanduser()

    def save(self, map_id, artifact, note):
        folder = self.root / map_id
        folder.mkdir(parents=True, exist_ok=True)
        tmp = folder / (ARTIFACT + ".tmp")
        tmp.write_bytes(artifact)
        os.replace(tmp, folder / ARTIFACT)
        (folder / META).write_text(json.dumps({"note": note}), encoding="utf-8")

    def load(self, map_id):
        path = self.root / map_id / ARTIFACT
        return path.read_bytes() if path.is_file() else None

    def delete(self, map_id):
        folder = self.root / map_id
        if not (folder / ARTIFACT).is_file():
            return False
        shutil.rmtree(folder)
        return True

    def entries(self):
        result = []
        if not self.root.is_dir():
            return result
        for folder in sorted(p for p in self.root.iterdir() if (p / ARTIFACT).is_file()):
            artifact = folder / ARTIFACT
            try:
                meta = json.loads((folder / META).read_text(encoding="utf-8"))
            except (OSError, ValueError):
                meta = {"note": ""}
            size = artifact.stat().st_size
            result.append({
                "map_id": folder.name,
                "has_spatial_artifact": True,
                "spatial_ok": size > 0,
                "artifact_size": size,
                "has_preview": False,
                "updated": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(artifact.stat().st_mtime)),
                "meta": meta,
            })
        return result


def _finite(*values):
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


class MapService:
    def __init__(self, core):
        self.core = core
        self.store = None

    def configure(self, store):
        self.store = store

    def _call(self, action, keys=("ok", "detail"), write=False):
        """Run `action` under the lock with the shared refusals (P5, P12, L5);
        `action` returns a dict of reply fields."""
        core = self.core
        empty = {k: "" for k in keys if k not in ("ok", "detail")}
        with core.lock:
            if not core.active:
                return {**empty, "ok": False, "detail": "provider is not active"}
            if write and core.robot_moving():
                return {**empty, "ok": False, "detail": "the robot is moving; stop it first"}
            try:
                return {**empty, "ok": True, "detail": "", **action()}
            except Exception as exc:  # noqa: BLE001
                return {**empty, "ok": False, "detail": f"backend error: {exc}"}

    @staticmethod
    def _fail(detail, **fields):
        return {"ok": False, "detail": detail, **fields}

    def save_map(self, map_id, note=""):
        def action():
            clean = sanitize(map_id)
            if not clean:
                return self._fail("map_id is empty", map_id="")
            self.store.save(clean, self.core.backend.map_export(), note or "")
            return {"map_id": clean, "detail": "saved"}
        return self._call(action, ("ok", "map_id", "detail"))

    def load_map(self, map_id, mode="localization", pose=None):
        def action():
            chosen = mode or "localization"
            if chosen not in MODES:
                return self._fail(f"mode must be one of {MODES}")
            if pose is not None and not _finite(*pose):
                return self._fail("initial pose must be finite")
            artifact = self.store.load(sanitize(map_id)) if sanitize(map_id) else None
            if artifact is None:
                return self._fail(f"no saved map '{sanitize(map_id)}'")
            backend = self.core.backend
            backend.map_import(artifact)
            backend.map_set_mode(chosen)
            if pose is not None:
                backend.map_set_pose(float(pose[0]), float(pose[1]), wrap(pose[2]), 0.0, 0.0)
            return {"detail": f"loaded in {chosen} mode"}
        return self._call(action, write=True)

    def list_maps(self):
        return self._call(lambda: {"maps_json": json.dumps(self.store.entries())},
                          ("ok", "detail", "maps_json"))

    def delete_map(self, map_id):
        def action():
            clean = sanitize(map_id)
            if not clean or not self.store.delete(clean):
                return self._fail(f"no saved map '{clean}'", map_id=clean)
            return {"map_id": clean, "detail": "deleted"}
        return self._call(action, ("ok", "map_id", "detail"))

    def switch_mode(self, mode):
        def action():
            if mode not in MODES:
                return self._fail(f"mode must be one of {MODES}")
            self.core.backend.map_set_mode(mode)
            return {"detail": f"mode is {mode}"}
        return self._call(action, write=True)

    def get_mode(self):
        return self._call(lambda: {"mode": self.core.backend.map_mode()},
                          ("ok", "mode", "detail"))

    def get_pose(self):
        def action():
            x, y, theta = self.core.backend.map_pose()
            return {"x": x, "y": y, "theta": wrap(theta),
                    "frame_id": self.core.cfg["map_frame"]}
        reply = self._call(action, ("ok", "x", "y", "theta", "frame_id", "detail"))
        if not reply["ok"]:
            reply.update(x=0.0, y=0.0, theta=0.0)
        return reply

    def pose_estimate(self, x, y, theta, cov_xy=0.0, cov_theta=0.0):
        def action():
            if not _finite(x, y, theta, cov_xy, cov_theta):
                return self._fail("pose and covariances must be finite")
            if cov_xy < 0 or cov_theta < 0:
                return self._fail("covariances must be >= 0")
            self.core.backend.map_set_pose(float(x), float(y), wrap(theta),
                                           float(cov_xy), float(cov_theta))
            return {"detail": "pose seeded"}
        return self._call(action, write=True)

    def reset_map(self):
        def action():
            self.core.backend.map_reset()
            return {"detail": "live map cleared"}
        return self._call(action, write=True)
