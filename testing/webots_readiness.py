# SPDX-License-Identifier: MulanPSL-2.0
"""Check the Webots deployment against rbnx caps -v on stdin."""

import sys

# Shared by the initial boot gate and the lifecycle reboot check.
REQUIRED_CAPS = [
    "robonix/primitive/camera/snapshot",
    "robonix/primitive/lidar/snapshot",
    "robonix/primitive/audio/list_devices",
    "robonix/primitive/audio/select_device",
    "robonix/primitive/audio/mic",
    "robonix/primitive/audio/speaker",
    "robonix/system/scene/list_objects",
    "robonix/system/scene/goal_near",
    "robonix/service/navigation/navigate",
    "robonix/service/navigation/navigate/status",
    "robonix/service/navigation/navigate/cancel",
    "robonix/skill/explore/explore",
    "robonix/skill/explore/explore/status",
    "robonix/skill/explore/explore/cancel",
    "robonix/service/map/save_map",
    "robonix/service/memory/remember",
    "robonix/service/memory/hybrid_search",
    "robonix/service/memory/promote",
    "robonix/service/speech/speak",
    "robonix/service/speech/speak/status",
    "robonix/service/speech/speak/cancel",
    "robonix/service/voiceprint/list",
]
REQUIRED_ACTIVE = [
    "scene", "tiago_camera", "tiago_lidar", "audio_driver",
    "mapping", "nav2", "memgraph", "speech", "voiceprint",
]
# Skills idle in INACTIVE until a consumer activates them, so "boot done"
# for a skill means rbnx has driven it out of REGISTERED (CMD_INIT accepted).
# Capability declaration alone races the executor: it refuses to auto-activate
# a skill that is still REGISTERED, and it never retries.
REQUIRED_INITIALIZED = ["explore"]


def missing_requirements(out: str) -> list[str]:
    """Return unmet Webots boot requirements from verbose Atlas output."""
    tokens = set(out.split())
    missing = [cap for cap in REQUIRED_CAPS if cap not in tokens]
    missing.extend(p for p in REQUIRED_ACTIVE if f"● {p} [ACTIVE]" not in out)
    for p in REQUIRED_INITIALIZED:
        if not any(f"● {p} [{state}]" in out for state in ("INACTIVE", "ACTIVE")):
            missing.append(p)
    return missing


if __name__ == "__main__":
    missing = missing_requirements(sys.stdin.read())
    if missing:
        print("Missing capabilities or providers:", ", ".join(missing))
    sys.exit(bool(missing))
