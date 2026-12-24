# Description: Arm adapter layer for the calibration tool — probes and reuses the
# merged arm+hand package's JakaDriver (arm + O6 hand over one jkrc session) and
# exposes the call surface used by the calibration scripts (same usage as
# AIIT-Roboarm arm/arm_base.Arm).
#
# The arm driver is not shipped with this tool: jkrc/hand/kinematics code lives in
# the merged package primitive-jaka-mini_with_linker_hand_o6-arm_hand-rbnx
# (jaka_arm/driver.py, MIT, same lineage as AIIT's jaka_ctrl_by_sdk.py); this
# module only probes + adapts thinly so the two implementations don't drift.
import glob
import math
import os
import sys

from scipy.spatial.transform import Rotation as R

from utils.config_getter import get_config_value
from utils.deploy_manifest import read_arm_ip, read_hover_pose, read_shutdown_home_joints

TOOL_ROOT = os.path.dirname(os.path.abspath(__file__))
DEPLOY_ROOT = os.path.dirname(os.path.dirname(TOOL_ROOT))

# Same as AIIT: gripper-down grasp pose with RZ defaulting to 0(+offset) (degrees, ZYX order)
DEFAULT_DOWN_EULER_DEG_ZYX = [0.0, 180.0, 0.0]


def _locate_jaka_package() -> str:
    """Return the package root containing jaka_arm/driver.py (import jaka_arm after sys.path.insert)."""
    candidates = []
    configured = get_config_value("jaka_arm_package_path", "", raise_if_missing=False)
    if configured:
        candidates.append(configured)
    for name in (
        "primitive-jaka-mini_with_linker_hand_o6-arm_hand-rbnx",
        # TG-9801-only legacy arm package
        "primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx",
    ):
        candidates.append(os.path.join(os.path.dirname(DEPLOY_ROOT), name))
    candidates.extend(
        sorted(glob.glob(os.path.join(DEPLOY_ROOT, "rbnx-boot", "cache", "*")))
    )
    candidates.extend(sorted(glob.glob(os.path.join(os.path.dirname(DEPLOY_ROOT), "*"))))
    for candidate in candidates:
        if os.path.exists(os.path.join(candidate, "jaka_arm", "driver.py")):
            return candidate
    raise ImportError(
        "cannot find the arm package (needs jaka_arm/driver.py in the merged or legacy arm package). Tried:\n  "
        + "\n  ".join(candidates)
        + "\nRun `bash build.sh` or `rbnx boot` first to populate rbnx-boot/cache/, "
        "or set jaka_arm_package_path in config.yaml."
    )


_PACKAGE_ROOT = _locate_jaka_package()
sys.path.insert(0, _PACKAGE_ROOT)
from jaka_arm.driver import GRIPPER_STROKE_M, JakaDriver  # noqa: E402

print(f"[calib_arm] arm package: {_PACKAGE_ROOT}", flush=True)


class CalibArm:
    """Maps the arm call surface used by the calibration scripts onto JakaDriver.

    Behaviour is aligned with AIIT-Roboarm's JakaBySDK (see the comments on each
    method). Difference: it does not home after connecting — AIIT resets in the
    constructor, whereas here the first action is prepare_for_manual_teach's
    side ready-to-drag pose.
    """

    def __init__(self):
        self._catch_rot_offset_deg = get_config_value("jaka_catch_rot_offset_deg", 0)
        # Same key as the deployment manifest: gripper = TG-9801; hand = LinkerHand O6.
        # The calibration scripts' open/close gesture drives the matching end
        # effector over the same jkrc connection (in hand mode this is the O6
        # open/full-grasp pose).
        self._end_effector = get_config_value("end_effector", "gripper")
        self._driver = JakaDriver(
            read_arm_ip(),
            joint_speed_rad_s=get_config_value("joint_speed_rad_s", 1.0),
            linear_speed_mm_s=get_config_value("linear_speed_mm_s", 100.0),
            end_effector=self._end_effector,
            hand_type=get_config_value("hand_type", "right"),
        )
        self._driver.connect()

    def get_arm_pose(self) -> tuple[list[float] | None, list[float] | None]:
        """Return (pos[m], [RZ, RY, RX] degrees); return (None, None) if the read fails."""
        pose = self._driver.get_tcp_pose()
        if pose is None:
            return None, None
        pos, rpy_rad = pose
        euler_zyx_deg = R.from_euler("xyz", rpy_rad).as_euler("zyx", degrees=True)
        return list(pos), euler_zyx_deg.tolist()

    def prepare_for_manual_teach(self) -> bool:
        """Before drag-based point collection, move to a gripper-down pose above the workspace to shorten the drag distance.

        The target xyz comes from manifest skill: jaka → hover_pose (the runtime
        pre-grasp hover pose above the workspace); falls back to [0.2, 0, 0.25]
        when absent. Orientation still uses this tool's gripper-down default
        (fixed by move_to), not hover_pose's rpy.
        """
        hover = read_hover_pose()
        pos = hover[:3] if hover else [0.2, 0.0, 0.25]
        return self.move_to(pos)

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
            self._driver.set_gripper_open_m(
                GRIPPER_STROKE_M if gripper_open_0to1 >= 0.5 else 0.0
            )
        return self._driver.move_pose(list(pos), [float(a) for a in rpy_rad])

    def move_to_home(self) -> bool:
        """Home: manifest primitive: jaka_arm → shutdown_home_joints (radians)."""
        return self._driver.move_joints_rad(read_shutdown_home_joints())

    def disconnect_arm(self):
        """AIIT-style teardown: home (gripper open) → disable torque and power off."""
        print("Resetting JAKA arm to initial state.")
        try:
            self._driver.set_gripper_open_m(GRIPPER_STROKE_M)
            self._driver.move_joints_rad(read_shutdown_home_joints())
        except Exception as e:
            print(f"Error during reset: {e}")
        self._driver.disconnect()
        print("Arm disconnected")
