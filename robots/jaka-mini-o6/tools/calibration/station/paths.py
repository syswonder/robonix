# Description: artifact paths for the web calibration station — shares intrinsics-data/ and artifacts/
# under tools/calibration/ with the legacy CLI tool; the two entry points interoperate (legacy --mode test reuses the new matrix).
#
# Attribute names align with agilex's paths convention (the shared code in common/ uses these names), plus
# read_manifest_intrinsics() for the "import intrinsics from manifest" button.
from pathlib import Path
import re

import numpy as np
import yaml

TOOL_ROOT = Path(__file__).resolve().parent.parent      # tools/calibration
DEPLOY_ROOT = TOOL_ROOT.parent.parent                   # deploy root

# Intrinsics: reuse the legacy tool's intrinsics-data/ (legacy Camera(undistort=True) also reads here)
INTRINSICS_DIR = TOOL_ROOT / "intrinsics-data"
CAMERA_MATRIX = INTRINSICS_DIR / "camera_matrix.npy"
DIST_COEFFS = INTRINSICS_DIR / "dist_coeffs.npy"

# Captured images for intrinsics calibration
ARTIFACTS = TOOL_ROOT / "artifacts"
INTRINSICS_IMAGES = ARTIFACTS / "intrinsics" / "images"

# Hand-eye calibration (reuses legacy file names: these are what calibrate_handeye_2d.py produces)
HANDEYE_DIR = ARTIFACTS
HOMOGRAPHY = HANDEYE_DIR / "2d_homography.npy"
HANDEYE_IMAGE_POINTS = HANDEYE_DIR / "2d_image_points.npy"
HANDEYE_ROBOT_POINTS = HANDEYE_DIR / "2d_robot_points.npy"

# Height measurement (produced by station/steps/measure_z.py): recorded TCP z when the fingertip touches the table
HEIGHTS = ARTIFACTS / "heights.json"

# Verify (produced by station/steps/verify.py): the latest "move there" record.
# The home card uses it to decide "verified" — verify has no artifact file, only this run record.
VERIFY_LAST = ARTIFACTS / "verify_last.json"

# The tool's own config.yaml (shared by legacy CLI and verify page; writes default_desktop_height)
CONFIG_YAML = TOOL_ROOT / "config.yaml"


def _manifest_candidates() -> list[Path]:
    """Manifest lookup order: local override first, then the checked-in one (same as build.sh/start.sh)."""
    return [DEPLOY_ROOT / "robonix_manifest.local.yaml",
            DEPLOY_ROOT / "robonix_manifest.yaml"]


def read_manifest_intrinsics() -> tuple[np.ndarray, np.ndarray, str]:
    """Read camera_matrix / dist_coeffs under manifest skill: name: jaka.

    Returns:
        (K 3x3, D, manifest file name)

    Raises:
        FileNotFoundError / KeyError / ValueError: missing manifest/fields or bad shapes.
    """
    for path in _manifest_candidates():
        if not path.exists():
            continue
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        for skill in data.get("skill") or []:
            if skill.get("name") != "jaka":
                continue
            cfg = skill.get("config") or {}
            if "camera_matrix" not in cfg or "dist_coeffs" not in cfg:
                raise KeyError(f"{path.name}: skill jaka is missing camera_matrix / dist_coeffs")
            K = np.array(cfg["camera_matrix"], dtype=np.float64)
            D = np.array(cfg["dist_coeffs"], dtype=np.float64)
            if K.shape != (3, 3):
                raise ValueError(f"camera_matrix shape is {K.shape}, expected (3, 3)")
            if D.ndim != 1:
                raise ValueError(f"dist_coeffs must be 1-D, got shape {D.shape}")
            return K, D, path.name
    raise FileNotFoundError("robonix_manifest.yaml / robonix_manifest.local.yaml not found")


def read_manifest_jaka_config() -> tuple[dict, str]:
    """Read the manifest skill: name: jaka config block (the measure_z page shows grasp_pose heights etc.)."""
    for path in _manifest_candidates():
        if not path.exists():
            continue
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        for skill in data.get("skill") or []:
            if skill.get("name") == "jaka":
                return (skill.get("config") or {}), path.name
    raise FileNotFoundError("no manifest with skill: jaka found")


def _height_line(key: str) -> re.Pattern:
    """Match a single-line `key: value` (keeps indentation; trailing comments allowed after the number)."""
    return re.compile(
        rf"^([ \t]*{re.escape(key)}:[ \t]*)([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)(.*)$",
        re.M,
    )


def _rewrite_line(path: Path, key: str, value: float) -> bool:
    """Replace a single-line `key: value` in place (keeps indentation and trailing comment).

    Line-level replacement only, no full YAML dump — the manifest has many hand-written comments that must stay intact.
    Returns False if the key is missing or the file does not exist.
    """
    if not path.exists():
        return False
    pattern = _height_line(key)
    text = path.read_text(encoding="utf-8")
    new_text, count = pattern.subn(
        lambda m: f"{m.group(1)}{round(float(value), 6)!r}{m.group(3)}", text)
    if count == 0:
        return False
    path.write_text(new_text, encoding="utf-8")
    return True


def _rewrite_pose_z(path: Path, key: str, z: float) -> bool:
    """Replace the third number (z) of the single-line `key: [x, y, z, rx, ry, rz]`, keeping the rest.

    Only z changes: the pose x/y/rpy are calibrated separately and must not move with the desktop value.
    """
    if not path.exists():
        return False
    pattern = re.compile(
        rf"^([ \t]*{re.escape(key)}:[ \t]*\[)([^]]*)(\])(.*)$", re.M)

    def repl(m: re.Match) -> str:
        parts = [p.strip() for p in m.group(2).split(",")]
        if len(parts) != 6:
            return m.group(0)
        parts[2] = repr(round(float(z), 6))
        return m.group(1) + ", ".join(parts) + m.group(3) + m.group(4)

    text = path.read_text(encoding="utf-8")
    new_text, count = pattern.subn(repl, text)
    if count == 0:
        return False
    path.write_text(new_text, encoding="utf-8")
    return True


def _fmt_yaml_value(value) -> str:
    if isinstance(value, (list, tuple)):
        return "[" + ", ".join(_fmt_yaml_value(v) for v in value) + "]"
    s = repr(float(value))
    # repr may emit exponent forms like `2e-05` without a decimal point; PyYAML (YAML 1.1)
    # would read that back as a string; pad it to `2.0e-05` so both PyYAML and rbnx JSON treat it as float.
    if "e" in s and "." not in s.split("e", 1)[0]:
        s = s.replace("e", ".0e", 1)
    return s


def _rewrite_list(path: Path, key: str, values) -> bool:
    """Replace a single-line `key: [..]` or multiline `key:` + `- ...` list value in place.

    Only changes this key's value lines: indentation and everything else stay intact (like `_rewrite_line`).
    Returns False if the key is missing or the file does not exist.
    """
    if not path.exists():
        return False
    lines = path.read_text(encoding="utf-8").splitlines()
    key_re = re.compile(rf"^(?P<ind>[ \t]*){re.escape(key)}:[ \t]*(?P<rest>.*)$")
    for i, line in enumerate(lines):
        m = key_re.match(line)
        if not m:
            continue
        ind, rest = m.group("ind"), m.group("rest")
        if rest.split("#", 1)[0].strip().startswith("["):
            # Inline style: replace the whole line
            lines[i] = f"{ind}{key}: {_fmt_yaml_value(list(values))}"
        else:
            # Multiline style: consume the deeper-indented `- ...` lines under this key
            j = i + 1
            while j < len(lines):
                mv = re.match(r"^([ \t]*)-", lines[j])
                if not mv or len(mv.group(1)) <= len(ind):
                    break
                j += 1
            if j == i + 1:
                return False
            item_ind = ind + "  "
            lines[i + 1:j] = [f"{item_ind}- {_fmt_yaml_value(v)}" for v in values]
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        return True
    return False


def write_manifest_intrinsics(camera_matrix, dist_coeffs) -> list[str]:
    """Write camera_matrix / dist_coeffs into both manifests (whichever exist), returning the written files.

    Line-level replacement touching only these two keys; K stays multiline, D keeps its original style (inline/multiline).
    Raises RuntimeError if nothing changed.
    """
    K = np.asarray(camera_matrix, dtype=np.float64)
    D = np.asarray(dist_coeffs, dtype=np.float64).ravel()
    if K.shape != (3, 3):
        raise ValueError(f"camera_matrix shape is {K.shape}, expected (3, 3)")
    written: list[str] = []
    for path in (DEPLOY_ROOT / "robonix_manifest.local.yaml",
                 DEPLOY_ROOT / "robonix_manifest.yaml"):
        if not path.exists():
            continue
        changed = _rewrite_list(path, "camera_matrix", K.tolist())
        changed = _rewrite_list(path, "dist_coeffs", D.tolist()) or changed
        if changed:
            written.append(path.name)
    if not written:
        raise RuntimeError("camera_matrix / dist_coeffs not found in either manifest")
    return written


def _write_manifests(edits: list[tuple[str, str, float]]) -> list[str]:
    """Apply [(kind, key, value)] line-level edits to both manifests (whichever exist).

    kind: "scalar" = `key: value`; "pose_z" = 6-element pose list, only z changes.
    Returns the files actually changed; raises RuntimeError if nothing changed.
    """
    written: list[str] = []
    for path in (DEPLOY_ROOT / "robonix_manifest.local.yaml",
                 DEPLOY_ROOT / "robonix_manifest.yaml"):
        if not path.exists():
            continue
        changed = False
        for kind, key, value in edits:
            if kind == "pose_z":
                changed = _rewrite_pose_z(path, key, value) or changed
            else:
                changed = _rewrite_line(path, key, value) or changed
        if changed:
            written.append(path.name)
    if not written:
        raise RuntimeError("no editable lines found in either manifest")
    return written


def write_desktop_height(desktop_z: float, tool_z: float | None = None,
                         grasp_z: float | None = None,
                         hover_z: float | None = None) -> list[str]:
    """Write the desktop/grasp/hover heights where they are consumed; returns the files actually changed.

    1. both manifests' skill: jaka → desktop_height = fingertip-touches-table z at six-finger 0.2 hand pose
    2. when grasp_z given → grasp_pose[2] (only z changes, x/y/rpy untouched)
    3. when hover_z given → hover_pose[2] (same)
    4. tools/calibration/config.yaml → default_desktop_height = tool_z (when given)

    grasp/hover are not derived from desktop: the hand is open when grasping, so the fingertip
    position differs from the measure_z hand pose (0.2); the operator fills the exact values on the measure_z page.
    """
    edits: list[tuple[str, str, float]] = [("scalar", "desktop_height", float(desktop_z))]
    if grasp_z is not None:
        edits.append(("pose_z", "grasp_pose", float(grasp_z)))
    if hover_z is not None:
        edits.append(("pose_z", "hover_pose", float(hover_z)))
    written = _write_manifests(edits)
    if tool_z is not None and _rewrite_line(CONFIG_YAML, "default_desktop_height", float(tool_z)):
        written.append(str(CONFIG_YAML.relative_to(DEPLOY_ROOT)))
    return written
