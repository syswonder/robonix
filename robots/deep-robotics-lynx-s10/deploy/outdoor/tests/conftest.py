"""Use installed dependencies on the robot or sibling source packages in the workspace."""

import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[3]
packages = ROOT / "packages"
framework = ROOT / "framework/robonix"
os.environ.setdefault(
    "OUTDOOR_PACKAGES_ROOT", str(packages if packages.exists() else WORKSPACE)
)
os.environ.setdefault(
    "OUTDOOR_FRAMEWORK_ROOT",
    str(framework if framework.exists() else WORKSPACE),
)
packages = Path(os.environ["OUTDOOR_PACKAGES_ROOT"])
navigation = packages / "services/navigation_outdoor"
sys.path[:0] = [
    str(WORKSPACE / "primitives/chassis/deep_robotics_lynx_s10/ros2"),
    str(WORKSPACE / "services/localization_outdoor"),
    str(WORKSPACE / "primitives/imu/wit"),
    str(navigation),
    str(navigation / "rbnx-build/codegen/proto_gen"),
    str(navigation / "rbnx-build/codegen/robonix_mcp_types"),
]
