# Description: reads authoritative arm values (controller IP, home joint angles,
# hover pose) from the deployment manifest — the single source shared by the
# calibration tool and the estop recovery script.

from pathlib import Path

import yaml

DEPLOY_ROOT = Path(__file__).resolve().parents[3]  # utils → calibration → tools → deploy root


def _section_config(section: str, entry: str) -> dict:
    """Return the config block of the first `section` entry named `entry` in the manifest (local override first)."""
    for fname in ("robonix_manifest.local.yaml", "robonix_manifest.yaml"):
        path = DEPLOY_ROOT / fname
        if not path.exists():
            continue
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        for item in data.get(section) or []:
            if item.get("name") == entry:
                return item.get("config") or {}
    return {}


def read_arm_ip() -> str:
    """Return the controller IP from the jaka_arm primitive config.

    Lookup order matches build.sh/start.sh: local override manifest first, then
    the checked-in one.

    Raises:
        FileNotFoundError: neither manifest exists or neither has primitive: jaka_arm.
        KeyError: the manifest jaka_arm is missing config.ip.
    """
    for name in ("robonix_manifest.local.yaml", "robonix_manifest.yaml"):
        path = DEPLOY_ROOT / name
        if not path.exists():
            continue
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        for primitive in data.get("primitive") or []:
            if primitive.get("name") != "jaka_arm":
                continue
            ip = (primitive.get("config") or {}).get("ip")
            if not ip:
                raise KeyError(f"{name}: primitive jaka_arm is missing config.ip")
            return str(ip)
    raise FileNotFoundError(
        f"no manifest with primitive: jaka_arm found under {DEPLOY_ROOT}"
    )


def read_shutdown_home_joints() -> list[float]:
    """Return the jaka_arm home joint angles (radians, 6): primitive: jaka_arm → config: shutdown_home_joints.

    Same source as the runtime primitive's exit homing target and the skill's
    `home_joints`. Falls back to all-zeros (JAKA reference pose) if missing or
    malformed.
    """
    raw = _section_config("primitive", "jaka_arm").get("shutdown_home_joints")
    if isinstance(raw, (list, tuple)) and len(raw) == 6:
        try:
            return [float(v) for v in raw]
        except (TypeError, ValueError):
            pass
    return [0.0] * 6


def read_hover_pose() -> list[float] | None:
    """Return skill: jaka → config: hover_pose ([x, y, z, rx, ry, rz]), or None if absent."""
    raw = _section_config("skill", "jaka").get("hover_pose")
    if isinstance(raw, (list, tuple)) and len(raw) >= 3:
        try:
            return [float(v) for v in raw]
        except (TypeError, ValueError):
            return None
    return None
