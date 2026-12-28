"""Typed arm protocol translated into the motion engine's state view."""
import math
import time
from uuid import uuid4


class ArmProtocol:
    def __init__(self, rpc, max_age_s=2.0):
        if isinstance(max_age_s, bool) or not 0 < max_age_s <= 10:
            raise ValueError("INVALID_CONFIG: arm_state_max_age_s must be in (0,10]")
        self.max_age = max_age_s
        self.rpc = rpc
        self.info = None
        self.instance = None
        self.actions = {}

    def metadata(self):
        info = self.rpc("info", {})
        if self.info and self.info.get("configuration_revision") != info.get("configuration_revision"):
            raise ValueError("CONFIG_CHANGED: refresh arm deployment")
        names = info["joint_names"]
        if (not info["instance_id"] or not info["base_frame_id"] or not info["controlled_frame_id"]
                or not names or len(names) != len(set(names)) or not all(names)):
            raise ValueError("INVALID_STATE: missing arm identity, frames or unique joint names")
        lower, upper = info.get("lower_limits_rad", []), info.get("upper_limits_rad", [])
        if (lower or upper) and (len(lower) != len(names) or len(upper) != len(names)
                or any(not math.isfinite(a) or not math.isfinite(b) or a > b for a, b in zip(lower, upper))):
            raise ValueError("INVALID_STATE: invalid joint limits")
        if self.info and any(info[k] != self.info[k] for k in ("joint_names", "base_frame_id", "controlled_frame_id")):
            raise ValueError("CONFIG_CHANGED: joint order or arm frames changed")
        if self.instance is not None and self.instance != info["instance_id"]:
            raise ValueError("PROVIDER_RESTART: reconcile arm before continuing")
        self.info = info
        self.instance = info["instance_id"]
        return info

    def call(self, method):
        if method == "arm_capabilities":
            info = self.metadata()
            ops = info["operations"]
            return dict(native_joint_move="move_joints" in ops, native_pose_move="move_pose" in ops and "CONTROLLER_PTP" in info["path_types"],
                        native_linear_move="move_pose" in ops and "CARTESIAN_LINEAR" in info["path_types"],
                        solve_ik="solve_ik" in ops, controlled_frame_id=info["controlled_frame_id"],
                        joint_names=info["joint_names"],
                        lower_limits_rad=info.get("lower_limits_rad", []),
                        upper_limits_rad=info.get("upper_limits_rad", []),
                        execute_trajectory="execute_trajectory" in ops, stop="stop" in ops,
                        ensure_enabled="enable" in ops, frame_id=info["base_frame_id"])
        if method == "state_snapshot":
            info = self.info or self.metadata()
            raw = self.rpc("get_state", {})
            if raw["instance_id"] != self.instance:
                raise ValueError("PROVIDER_RESTART: reconcile arm before continuing")
            age = time.time()-raw["sampled_at_unix_s"]
            if not math.isfinite(age) or not 0 <= age <= self.max_age:
                raise ValueError("STALE_STATE: arm acquisition timestamp invalid")
            names = raw["joint_names"]
            if len(names) != len(set(names)) or set(names) != set(info["joint_names"]) or len(names) != len(raw["positions_rad"]):
                raise ValueError("JOINT_SET_MISMATCH")
            positions = dict(zip(names, raw["positions_rad"]))
            if not all(math.isfinite(v) for v in positions.values()):
                raise ValueError("INVALID_STATE: nonfinite joint feedback")
            stationary = raw["motion_state"] == "IDLE"
            faults = raw["faults"][:]
            if raw["fault_state"] != "CLEAR" or raw["control_source"] != "EXTERNAL":
                faults.append("CONTROL_NOT_EXTERNAL_OR_FAULT_UNKNOWN")
            policy = info.get("enable_policy", "REQUIRED")
            if (policy not in ("REQUIRED", "NOT_APPLICABLE")
                    or (policy == "NOT_APPLICABLE") != (raw["drive_state"] == "NOT_APPLICABLE")):
                faults.append("ENABLE_POLICY_MISMATCH")
            enabled = raw["drive_state"] in ("ENABLED", "NOT_APPLICABLE")
            result = dict(joint_names=info["joint_names"], drive_state=raw["drive_state"], joints_rad=[positions[n] for n in info["joint_names"]],
                          stationary=stationary, faults=faults, enabled=enabled,
                          ready=enabled and stationary and not faults, feedback_age_s=age)
            if raw["pose_valid"]:
                if raw["frame_id"] != info["base_frame_id"] or raw["controlled_frame_id"] != info["controlled_frame_id"]:
                    raise ValueError("FRAME_MISMATCH: arm pose and configured frames differ")
                if len(raw["position_m"]) != 3 or len(raw["quaternion_xyzw"]) != 4:
                    raise ValueError("INVALID_STATE: malformed pose")
                if not all(math.isfinite(v) for v in raw["position_m"]+raw["quaternion_xyzw"]) or abs(sum(v*v for v in raw["quaternion_xyzw"])-1) > .002:
                    raise ValueError("INVALID_STATE: invalid pose feedback")
                result["pose"] = dict(frame_id=raw["frame_id"], position_m=raw["position_m"], quaternion_xyzw=raw["quaternion_xyzw"])
            return result
        if method == "ensure_enabled":
            state = self.call("state_snapshot")
            if not state["enabled"]:
                if state.get("drive_state") != "DISABLED" or not state["stationary"] or state["faults"]:
                    raise ValueError("DEVICE_NOT_READY: cannot enable unknown or unsafe drive state")
                if "enable" not in self.info["operations"]:
                    raise ValueError("MISSING_CAPABILITY: arm/enable")
                if not self.rpc("enable", {"enabled": True}).get("confirmed"):
                    raise ValueError("ENABLE_OUTCOME_UNKNOWN: drive state not confirmed")
            return self.call("state_snapshot")
        if method == "stop_motion":
            result = self.rpc("stop", {})
            return dict(result, stopped=bool(result.get("stopped") and result.get("stationary_confirmed") and result.get("queue_cleared")))
        raise ValueError(f"UNSUPPORTED: {method}")

    def exchange(self, method, payload):
        info = self.info or self.metadata()
        if method == "check_pose":
            if "solve_ik" not in info["operations"]:
                raise ValueError("MISSING_CAPABILITY: use model planning or a declared controller IK solver")
            raw = self.rpc("solve_ik", payload["pose"])
            names = raw["joint_names"]
            values = raw["positions_rad"]
            if (len(names) != len(set(names)) or set(names) != set(info["joint_names"])
                    or len(values) != len(names) or not all(map(math.isfinite, values))):
                raise ValueError("INVALID_STATE: invalid IK solution")
            by_name = dict(zip(names, values))
            return {"joints_rad": [by_name[n] for n in info["joint_names"]]}
        if method in ("native_motion_status", "trajectory_status"):
            key = payload["operation_id"]
            action, request_id = self.actions[key]
            raw = self.rpc(action + "/status", {"run_id": key, "request_id": ""})
            expected = {"PENDING": "PENDING_RESULT", "RUNNING": "PENDING_RESULT",
                        "SUCCEEDED": "CONFIRMED", "FAILED": "CONFIRMED",
                        "CANCELED": "CONFIRMED", "TIMEOUT": "CONFIRMED"}
            if (not raw["known"] or raw.get("run_id") != key or raw.get("request_id") != request_id
                    or raw.get("state") not in expected or raw.get("outcome") != expected[raw["state"]]):
                return {"state": "OUTCOME_UNKNOWN", "message": "Controller execution outcome is unknown"}
            return raw
        if method == "cancel_motion":
            key = payload["operation_id"]
            action, _ = self.actions[key]
            return self.rpc(action + "/cancel", {"run_id": key, "request_id": ""})
        action = {"execute_trajectory": "execute_trajectory", "native_move_pose": "move_pose", "native_move_joints": "move_joints"}.get(method)
        if not action or action not in info["operations"]:
            raise ValueError(f"MISSING_CAPABILITY: {method}")
        request = dict(request_id=uuid4().hex, deadline_unix_s=time.time()+10, speed_scale=payload["speed_scale"])
        request.update(expected_instance_id=info["instance_id"],
                       expected_configuration_revision=info.get("configuration_revision", ""))
        if action == "execute_trajectory":
            trajectory = payload["trajectory"]
            names = trajectory["joint_names"]
            if len(set(names)) != len(names) or set(names) != set(info["joint_names"]):
                raise ValueError("JOINT_SET_MISMATCH: trajectory and arm differ")
            previous = -1
            if not trajectory["points"]:
                raise ValueError("INVALID_TRAJECTORY: empty path")
            for point in trajectory["points"]:
                stamp = point["time_from_start"]
                t = stamp["sec"] * 10**9 + stamp["nanosec"]
                if t <= previous or not 0 <= stamp["nanosec"] < 10**9:
                    raise ValueError("INVALID_TRAJECTORY: nonmonotonic time")
                previous = t
                for field in ("positions", "velocities", "accelerations"):
                    values = point.get(field, [])
                    if (field == "positions" or values) and (len(values) != len(names) or not all(map(math.isfinite, values))):
                        raise ValueError("INVALID_TRAJECTORY: invalid joint values")
            request.update(trajectory=trajectory, speed_scale=1.0)
        elif action == "move_joints":
            positions = payload["joints_rad"]
            if len(positions) != len(info["joint_names"]) or not all(map(math.isfinite, positions)):
                raise ValueError("JOINT_SET_MISMATCH: invalid joint target")
            if any(not lo <= q <= hi for q, lo, hi in zip(
                    positions, info.get("lower_limits_rad", []), info.get("upper_limits_rad", []))):
                raise ValueError("JOINT_LIMIT: target outside arm/info limits")
            request.update(joint_names=info["joint_names"], positions_rad=positions)
        else:
            request.update(payload["pose"], controlled_frame_id=info["controlled_frame_id"],
                           path_type={"free": "CONTROLLER_PTP", "linear": "CARTESIAN_LINEAR"}[payload["path"]])
            if request["path_type"] not in info["path_types"]:
                raise ValueError("MISSING_CAPABILITY: unsupported motion path")
        try:
            result = self.rpc(action, request)
        except ValueError:
            raise
        except Exception:
            # Read-only reconciliation; never resubmit an ambiguous physical action.
            result = self.rpc(action+"/status", {"run_id": "", "request_id": request["request_id"]})
            if not result.get("known") or result.get("request_id") != request["request_id"]:
                raise RuntimeError("OUTCOME_UNKNOWN: lost motion acknowledgement")
        if (not result.get("run_id") or result.get("accepted") is False
                or result.get("outcome") == "INDETERMINATE" or result.get("run_id") in self.actions):
            raise RuntimeError("OUTCOME_UNKNOWN: missing arm run identity")
        # The motion service serializes dispatch; keep recent completed IDs for diagnostics.
        if len(self.actions) >= 512:
            self.actions.pop(next(iter(self.actions)))
        self.actions[result["run_id"]] = (action, request["request_id"])
        return result
