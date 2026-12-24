# Description: Arm/gripper adapter layer for the calibration tool — probes and reuses
# the main repo's primitives/arm/jaka_mini JakaDriver (arm + RS485 transport)
# and primitives/gripper/tg9801's TG-9801 register driver, exposing the call
# surface used by the calibration scripts (same usage as AIIT-Roboarm arm/arm_base.Arm).
#
# The drivers are not shipped with this tool: jkrc/kinematics live in the arm package
# (jaka_arm/driver.py, rs485.py, MIT, same lineage as AIIT's jaka_ctrl_by_sdk.py), and the
# TG-9801 register/gripper semantics live in the gripper package (jaka_gripper/gripper.py).
# Both share a single jkrc session (JakaDriver exposes rs485_transport()); this module only probes + adapts thinly.
import glob
import math
import os
import sys

from scipy.spatial.transform import Rotation as R

from utils.config_getter import get_config_value

TOOL_ROOT = os.path.dirname(os.path.abspath(__file__))
DEPLOY_ROOT = os.path.dirname(os.path.dirname(TOOL_ROOT))
# Main repo root (${ROBONIX_SOURCE_PATH}); by default walks up from this directory to the repo root.
REPO_ROOT = os.environ.get("ROBONIX_SOURCE_PATH") or os.path.dirname(
    os.path.dirname(DEPLOY_ROOT)
)

# Same as AIIT: gripper-down grasp pose with RZ defaulting to 0(+offset) (degrees, ZYX order)
DEFAULT_DOWN_EULER_DEG_ZYX = [0.0, 180.0, 0.0]


def _locate_package(
    config_key: str, source_relative: str, probe: str, label: str
) -> str:
    candidates = []
    configured = get_config_value(config_key, "", raise_if_missing=False)
    if configured:
        candidates.append(configured)
    candidates.append(os.path.join(REPO_ROOT, source_relative))
    candidates.extend(
        sorted(glob.glob(os.path.join(DEPLOY_ROOT, "rbnx-boot", "cache", "*")))
    )
    for candidate in candidates:
        if os.path.exists(os.path.join(candidate, probe)):
            return candidate
    raise ImportError(
        f"cannot find {label} (needs {probe}). Tried:\n  "
        + "\n  ".join(candidates)
        + f"\nMake sure the main repo contains the corresponding primitive "
        f"(or set ROBONIX_SOURCE_PATH), run `bash build.sh` / `rbnx boot` "
        f"to populate rbnx-boot/cache/, or set {config_key} in config.yaml."
    )


_PACKAGE_ROOT = _locate_package(
    "jaka_arm_package_path",
    os.path.join("primitives", "arm", "jaka_mini"),
    os.path.join("jaka_arm", "rs485.py"),
    "arm package primitives/arm/jaka_mini",
)
_GRIPPER_PACKAGE_ROOT = _locate_package(
    "jaka_gripper_package_path",
    os.path.join("primitives", "gripper", "tg9801"),
    os.path.join("jaka_gripper", "gripper.py"),
    "gripper package primitives/gripper/tg9801",
)
for _root in (_PACKAGE_ROOT, _GRIPPER_PACKAGE_ROOT):
    if _root not in sys.path:
        sys.path.insert(0, _root)
from jaka_arm.driver import JakaDriver  # noqa: E402
from jaka_gripper.gripper import Tg9801Gripper  # noqa: E402

print(
    f"[calib_arm] arm package: {_PACKAGE_ROOT}; gripper package: {_GRIPPER_PACKAGE_ROOT}",
    flush=True,
)


class CalibArm:
    """Maps the arm call surface used by the calibration scripts onto JakaDriver.

    Behaviour is aligned with AIIT-Roboarm's JakaBySDK (see the comments on each
    method). Difference: it does not home after connecting — AIIT resets in the
    constructor, whereas here the first action is prepare_for_manual_teach's
    side ready-to-drag pose.
    """

    def __init__(self):
        self._catch_rot_offset_deg = get_config_value("jaka_catch_rot_offset_deg", 0)
        self._driver = JakaDriver(
            get_config_value("arm_port"),
            joint_speed_rad_s=get_config_value("joint_speed_rad_s", 1.0),
            linear_speed_mm_s=get_config_value("linear_speed_mm_s", 100.0),
        )
        self._driver.connect()
        self._transport = self._driver.rs485_transport()
        if self._transport is None:
            raise RuntimeError("JAKA controller is not connected; cannot establish RS485 transport")
        self._transport.configure()
        self._gripper = Tg9801Gripper(self._transport)
        self._gripper_force = 50
        self._gripper_speed = 1100
        self._gripper.set_target_force(self._gripper_force)

    def get_arm_pose(self) -> tuple[list[float] | None, list[float] | None]:
        """Returns (pos[m], [RZ, RY, RX] degrees); returns (None, None) if the read fails."""
        pose = self._driver.get_tcp_pose()
        if pose is None:
            return None, None
        pos, rpy_rad = pose
        euler_zyx_deg = R.from_euler("xyz", rpy_rad).as_euler("zyx", degrees=True)
        return list(pos), euler_zyx_deg.tolist()

    def prepare_for_manual_teach(self) -> bool:
        """Before drag-based point collection, move to a gripper-down pose above the workspace to shorten the drag distance."""
        return self.move_to([0.2, 0.0, 0.25])

    def disable_torque(self):
        # Deliberately a no-op, same as AIIT: point collection drags with the
        # end-effector free button (hold = drag, release = lock). Software
        # drag_mode_enable times out and self-locks and repeatedly drops out of
        # drag between points, so it is not used. Keeping the arm enabled is
        # enough; the free button releases the brake while enabled.
        print("JAKA: hold the end-effector free button to drag the arm for point collection (release to lock).")

    def move_to(
        self,
        pos: list[float],
        gripper_open_0to1: float | None = None,
        rot_rad: float | int | None = None,
    ) -> bool:
        """Cartesian move; orientation = gripper down (ZYX [RZ, 180, 0], same as AIIT).

        rot_rad overrides RZ and adds jaka_catch_rot_offset_deg (same source as
        the runtime grasp orientation). The linear/IK fallback strategy is
        handled by JakaDriver.move_pose.
        """
        if len(pos) != 3:
            raise ValueError("invalid position format, expected [x, y, z]")

        target_euler = list(DEFAULT_DOWN_EULER_DEG_ZYX)
        if rot_rad is not None:
            target_euler[0] = math.degrees(rot_rad) + self._catch_rot_offset_deg
        rpy_rad = R.from_euler("zyx", target_euler, degrees=True).as_euler("xyz")

        if gripper_open_0to1 is not None:
            if not 0 <= gripper_open_0to1 <= 1:
                raise ValueError("gripper_open_0to1 must in [0, 1]")
            # TG-9801 adaptive mode is binary: >= half stroke opens (release), otherwise grip
            if gripper_open_0to1 >= 0.5:
                self._gripper.release(self._gripper_speed)
            else:
                self._gripper.grip(self._gripper_speed)
        return self._driver.move_pose(list(pos), [float(a) for a in rpy_rad])

    def move_to_home(self) -> bool:
        """All-zero joint pose (same as AIIT's move_to_home)."""
        return self._driver.move_joints_rad([0.0] * 6)

    def disconnect_arm(self):
        """AIIT-style teardown: home (gripper open) → disable torque and power off."""
        print("Resetting JAKA arm to initial state.")
        try:
            self._gripper.release(self._gripper_speed)
            self._driver.move_joints_rad([0.0] * 6)
        except Exception as e:
            print(f"Error during reset: {e}")
        self._driver.disconnect()
        print("Arm disconnected")
