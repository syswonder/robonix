"""Nova2 frame, unit and readiness checks for the standard arm operations."""
import math

from .controller import quaternion_to_euler, vector
from .protocol import ControllerError


class PickArm:
    def __init__(self, controller):
        self.controller = controller

    def state(self):
        state = self.controller.state()
        if "pose_mm_deg" not in state or "quaternion_xyzw" not in state:
            detail = "; ".join(state["dashboard_errors"]) or "no valid User0/Tool0 pose"
            raise ControllerError(f"DEVICE_NOT_READY: TCP pose unavailable: {detail}")
        pose = {"frame_id": "base", "position_m": [n / 1000 for n in state["pose_mm_deg"][:3]],
                "quaternion_xyzw": state["quaternion_xyzw"]}
        stationary = max(map(abs, state["joint_velocity_deg_s"])) <= 0.5 and not state["running"]
        faults = [key for key in ("error", "collision", "paused") if state[key]]
        if state["fault"]:
            faults.append(state["fault"])
        faults.extend(state["dashboard_errors"])
        for name, status in state.get("control_connections", {}).items():
            if status["broken"]:
                faults.append(f"{name} TCP port {status['port']} unavailable: {status['last_failure']}")
        if state["mode"] not in (4, 5, 7):
            faults.append(f"robot mode {state['mode']} ({state['mode_name']})")
        if state["feedback_user"] != 0 or state["feedback_tool"] != 0:
            faults.append("unexpected controller frame")
        return {"pose": pose, "stationary": stationary, "enabled": state["enabled"],
                "ready": state["mode"] == 5 and stationary and not faults,
                "faults": faults, "feedback_age_s": state["feedback_age_s"],
                "mode": state["mode"], "mode_name": state["mode_name"],
                "pose_source": state.get("pose_source", "dashboard_user0_tool0"),
                "joints_rad": [math.radians(n) for n in state["joints_deg"]]}

    def enable(self):
        state = self.state()
        if state["faults"] or not state["stationary"]:
            raise ControllerError("DEVICE_NOT_READY: enabling requires stationary, fault-free feedback")
        if state["enabled"]:
            if not state["ready"]:
                raise ControllerError("DEVICE_NOT_READY: enabled arm is not ready")
            return state
        try:
            self.controller.enable()
            return self.state()
        except ControllerError as error:
            raise ControllerError(f"ENABLE_OUTCOME_UNKNOWN: enable was not confirmed: {error}") from error

    @staticmethod
    def parse_pose(pose):
        if pose["frame_id"] != "base":
            raise ValueError("Expected the base frame (controller User0/Tool0)")
        position = [n * 1000 for n in vector(pose["position_m"], 3, "position_m")]
        return position + quaternion_to_euler(pose["quaternion_xyzw"])

    @staticmethod
    def speed(payload):
        scale = payload["speed_scale"]
        if isinstance(scale, bool) or not math.isfinite(scale) or not 0.01 <= scale <= 1:
            raise ValueError("speed_scale must be in [0.01, 1]")
        return round(scale * 100)

    def check_pose(self, payload):
        angles = self.controller.inverse_kinematics(self.parse_pose(payload["pose"]))["joints_deg"]
        return {"joints_rad": [math.radians(n) for n in angles]}
