# Description: JAKA arm session — maps the arm interface the station needs onto this deployment's
# CalibArm (thin adapter; inside is the arm package's JakaDriver/jkrc, see tools/calibration/calib_arm.py).
#
# Matches agilex common/robot/direct.py's interface so the three steps can share it:
#   end_pos() / status() / take_over() / enable_and_take_control() / move_joints(deg) / close()
#
# Differences (intentional):
#   * Teaching is not "enter/exit teach mode" but the operator holding the end-effector free button (hardware). So status()'s
#     teach_status merely reflects is_in_drag_mode() — the hand-eye page uses it as a "still dragging"
#     hint, not a hard state machine.
#   * The start pose is not a joint-angle file but CalibArm.prepare_for_manual_teach() (xyz from manifest
#     skill.jaka → hover_pose, gripper down) — matches legacy CLI behavior; calibration point recording starts here.
#   * Before each arm move, best-effort check e-stop/drag status (jkrc's return shape is not guaranteed; parse failures
#     only log and do not block); refuse to move during e-stop.
import numpy as np

from calib_arm import CalibArm


class JakaArm:
    """JAKA calibration session. Constructing connects the controller (login/power on/enable/end effector ready), same as legacy."""

    def __init__(self):
        self._calib = CalibArm()
        self._driver = self._calib._driver

        # ---------- feedback ----------

    def end_pos(self) -> list[float]:
        """End-effector position [x, y, z] (metres); raises RuntimeError on read failure."""
        pose = self._driver.get_tcp_pose()
        if pose is None:
            raise RuntimeError("failed to read end-effector pose (controller unresponsive)")
        return [float(v) for v in pose[0]]

    def is_estop(self) -> bool | None:
        """Whether e-stop is pressed; returns None when unreadable (not treated as e-stop, only logged)."""
        return self._rc_flag("is_in_estop")

    def is_in_drag_mode(self) -> bool | None:
        """Whether currently dragged by the free button; returns None when unreadable."""
        return self._rc_flag("is_in_drag_mode")

    def status(self) -> dict:
        drag = self.is_in_drag_mode()
        return {
            # legacy teach status 0x01 ≡ dragging
            "teach_status": 0x01 if drag else 0x00,
            "dragging": drag,
            "estop": self.is_estop(),
        }

    def _rc_flag(self, name: str) -> bool | None:
        rc = getattr(self._driver, "_rc", None)
        fn = getattr(rc, name, None) if rc is not None else None
        if fn is None:
            return None
        try:
            ret = fn()
        except Exception as e:  # noqa: BLE001
            print(f"[jaka_arm] failed to read {name}: {e}", flush=True)
            return None
        if isinstance(ret, tuple):
            ret = ret[0]
        if isinstance(ret, (int, float, bool)):
            return bool(ret)
        return None

        # ---------- motion ----------

    def enable_and_take_control(self) -> bool:
        """The driver already powered on and enabled on connect; only check e-stop here."""
        return self._check_motion_allowed() is None

    def take_over(self) -> bool:
        """Take over after exiting teach (releasing the free button) — JAKA side only checks not dragging/e-stop."""
        return self._check_motion_allowed() is None

    def _check_motion_allowed(self) -> str | None:
        if self.is_estop():
            return "e-stop is pressed — release and reset the e-stop before moving the arm"
        return None

    def move_joints(self, target_deg: list[float]) -> bool:
        """Move joints (degrees). Raises RuntimeError on e-stop/error so the page shows the reason."""
        err = self._check_motion_allowed()
        if err:
            raise RuntimeError(err)
        if len(target_deg) != 6:
            raise ValueError(f"expected 6 joint angles, got {len(target_deg)}")
        ok = self._driver.move_joints_rad([float(np.radians(a)) for a in target_deg])
        if not ok:
            raise RuntimeError("joint move failed (out of limits, no solution, or not reached)")
        return True

    def start_pose(self) -> bool:
        """Move to the start/observation pose (gripper down, above the workspace), same as the legacy prepare pose.

        Note: it is a Cartesian move; the driver may fall back to controller IK; returns False on failure,
        and the caller shows the operator the plain hint "drag the arm to the observation pose with the free button".
        """
        err = self._check_motion_allowed()
        if err:
            raise RuntimeError(err)
        return bool(self._calib.prepare_for_manual_teach())

    def move_to(self, pos: list[float], gripper_open_0to1: float | None = None) -> bool:
        """Cartesian move (verify/measure_z pages): gripper down, z given by the caller."""
        err = self._check_motion_allowed()
        if err:
            raise RuntimeError(err)
        return bool(self._calib.move_to(pos, gripper_open_0to1=gripper_open_0to1))

    def move_to_keep_orientation(self, pos: list[float],
                                  slow_mm_s: float | None = None) -> bool:
        """Keep the current end-effector orientation, move position only (height fine-tuning).

        Fine-tuning height must not also straighten the gripper — the operator's chosen orientation stays; only xyz changes.
        Orientation is the current TCP rpy passed as-is to move_pose; fall back to controller IK when linear fails.

        When slow_mm_s is given, temporarily use this Cartesian speed (mm/s) and restore the original afterwards
        regardless of success — the default 100 mm/s is too dangerous with the fingertip against the table. None = driver config speed.
        """
        err = self._check_motion_allowed()
        if err:
            raise RuntimeError(err)
        pose = self._driver.get_tcp_pose()
        if pose is None:
            raise RuntimeError("failed to read end-effector pose (controller unresponsive)")
        _pos, rpy_rad = pose
        if slow_mm_s is None:
            return bool(self._driver.move_pose([float(v) for v in pos],
                                               [float(v) for v in rpy_rad]))
        driver = self._driver
        original = driver._linear_speed_mm_s
        driver._linear_speed_mm_s = min(original, float(slow_mm_s))
        try:
            return bool(driver.move_pose([float(v) for v in pos],
                                         [float(v) for v in rpy_rad]))
        finally:
            driver._linear_speed_mm_s = original

    def set_hand_joint_positions_normalized(self, values: list[float]) -> bool:
        """Write six-finger openness [0,1] (0 = open, 1 = fully flexed/closed).

        The measure_z page always uses [0.2]*6; out-of-range values are rejected by the driver (not clipped), so the caller validates first.
        """
        err = self._check_motion_allowed()
        if err:
            raise RuntimeError(err)
        return bool(self._driver.set_hand_joint_positions_normalized(
            [float(v) for v in values]))

        # ---------- teardown ----------

    def close(self) -> None:
        """Disconnect the controller (home + disable and power off, see CalibArm.disconnect_arm). Idempotent."""
        try:
            self._calib.disconnect_arm()
        except Exception as e:  # noqa: BLE001
            print(f"[jaka_arm] failed to disconnect arm: {e}", flush=True)
