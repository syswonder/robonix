"""Tool actions and measured evidence, independent of device and axis names."""

import math
import time


class EndEffector:
    def __init__(self, client, config):
        self.client = client
        self.kind = config.get("end_effector_kind", "gripper")
        if self.kind not in ("gripper", "hand"):
            raise ValueError(
                "INVALID_CONFIG: end_effector_kind must be gripper or hand"
            )
        self.max_age = config.get("tool_feedback_max_age_s", 2.0)
        if isinstance(self.max_age, bool) or not 0 < self.max_age <= 10:
            raise ValueError("INVALID_CONFIG: tool_feedback_max_age_s must be in (0,10]")
        self.width_required = False
        self.transport = config.get("hand_feedback_transport", "mcp")
        self.gripper_transport = config.get("gripper_feedback_transport", "grpc")
        if self.gripper_transport not in ("ros2", "grpc") or self.transport not in ("ros2", "mcp"):
            raise ValueError("INVALID_CONFIG: unknown feedback transport")
        self.info = None
        self.last_action = None

    def state(self):
        if self.kind == "hand":
            if self.transport == "ros2":
                state = self.client.hand_state()
            else:
                measured = self.client.call("hand", "get_state")
                state = dict(joints=measured["state"]["joints"], moving=measured["moving"],
                             faults=measured["faults"], sampled_at_unix_s=measured["sampled_at_unix_s"])
                contacts = measured["contacts"]
                valid = measured["contact_forces_valid"]
                if type(valid) is not bool or not isinstance(contacts, list) or (not valid and contacts):
                    raise ValueError("INVALID_STATE: inconsistent hand contact validity")
                if valid:
                    forces = {}
                    for site in contacts:
                        name, force = site["name"], site["force_n"]
                        if (not isinstance(name, str) or not name.strip() or name in forces
                                or type(force) not in (int, float) or not math.isfinite(force) or force < 0):
                            raise ValueError("INVALID_STATE: invalid contact site or force")
                        forces[name] = force
                    state["contact_forces_n"] = forces
        else:
            if self.gripper_transport == "grpc":
                result = self.client.gripper_state()
                if result.get("faults"):
                    raise ValueError(f"DEVICE_FAULT: {result['faults']}")
                measured = result["state"]
            else:
                measured = self.client.topic_snapshot("gripper", "state", "gripper/msg/GripperState")
            if measured["grasp_state"] not in (1, 2, 3) or measured[
                "motion_state"
            ] not in (1, 2):
                raise ValueError("STALE_FEEDBACK: gripper contact or motion is unknown")
            stamp = measured["stamp"]
            if (type(stamp["sec"]) is not int or type(stamp["nanosec"]) is not int
                    or not 0 <= stamp["nanosec"] < 10**9):
                raise ValueError("STALE_FEEDBACK: invalid gripper acquisition time")
            if measured["opening_width_valid"] and (
                    not math.isfinite(measured["opening_width_m"]) or measured["opening_width_m"] < 0):
                raise ValueError("INVALID_STATE: invalid measured jaw opening")
            state = {
                "grasp_state": measured["grasp_state"],
                "holding": measured["grasp_state"] == 2,
                "moving": measured["motion_state"] == 1,
                "faults": [],
                "sampled_at_unix_s": stamp["sec"] + stamp["nanosec"] / 1e9,
                "opening_width_valid": measured["opening_width_valid"],
                "opening_width_m": measured["opening_width_m"],
            }
        if type(state.get("moving")) is not bool:
            raise ValueError("STALE_FEEDBACK: unknown tool motion")
        if self.kind == "gripper" and type(state.get("holding")) is not bool:
            raise ValueError("STALE_FEEDBACK: unknown gripper contact")
        if self.kind == "hand":
            axes = [item["name"] for item in state["joints"]]
            if (not axes or len(axes) != len(set(axes)) or not all(axes)
                    or (self.info and set(axes) != {item["name"] for item in self.info["joints"]})
                    or not all(type(item["value"]) in (int, float) and 0 <= item["value"] <= 1 for item in state["joints"])):
                raise ValueError("INVALID_STATE: invalid measured hand axes")
        if state.get("grasp_state") == 3:
            raise ValueError("GRASP_SLIPPING: contact is slipping; tool is not empty")
        if state.get("faults"):
            raise ValueError(f"DEVICE_FAULT: end effector reports {state['faults']}")
        stamp = state.get("sampled_at_unix_s")
        if (
            not isinstance(stamp, (int, float))
            or not math.isfinite(stamp)
            or not 0 <= time.time() - stamp <= self.max_age
        ):
            raise ValueError("STALE_FEEDBACK: end effector feedback is stale")
        return state

    def require(self, profile):
        if profile["end_effector"]["kind"] != self.kind:
            raise ValueError("MISSING_CAPABILITY: profile and installed tool differ")
        if self.kind == "gripper":
            info = self.client.call("gripper", "info")
            if not (
                info.get("grip_without_expected_object_width_supported")
                or info.get("grip_with_expected_object_width_supported")
            ):
                raise ValueError(
                    "MISSING_CAPABILITY: supported grip request form required"
                )
            self.info = info
            tool = profile["end_effector"]
            if (
                tool.get("use_expected_width", False)
                and not info["grip_with_expected_object_width_supported"]
            ):
                raise ValueError(
                    "MISSING_CAPABILITY: expected-width grip form is unsupported"
                )
            self.width_required = (tool.get("use_expected_width", False)
                                   or not info["grip_without_expected_object_width_supported"])
            if info.get("opening_width_range_valid") and not (
                    0 <= info["min_opening_width_m"] <= info["max_opening_width_m"]
                    and math.isfinite(info["max_opening_width_m"])):
                raise ValueError("INVALID_STATE: invalid gripper opening range")
            if tool.get("relative_effort", 0) and not info["grip_effort_configurable"]:
                raise ValueError("MISSING_CAPABILITY: relative effort unsupported")
            if tool.get("relative_speed", 0) and not (
                info["grip_speed_configurable"] and info["open_speed_configurable"]
            ):
                raise ValueError("MISSING_CAPABILITY: relative speed unsupported")
        else:
            info = self.client.call("hand", "info")
            self.info = info
            names = {item["name"] for item in info["joints"]}
            if not all(names) or len(names) != len(info["joints"]):
                raise ValueError("INVALID_STATE: duplicate or empty hand axes")
            for targets in profile["end_effector"]["postures"].values():
                if not set(targets) <= names:
                    raise ValueError(
                        "MISSING_CAPABILITY: configured hand axes absent from hand/info"
                    )
            for field in ("joint_speed_limits", "joint_torque_limits"):
                if not set(profile["end_effector"].get(field, {})) <= names:
                    raise ValueError(
                        "MISSING_CAPABILITY: hand preset contains unknown axes"
                    )
        measured = self.state()
        if self.kind == "hand":
            tool = profile["end_effector"]
            used = {name for posture in tool["postures"].values() for name in posture}
            if not used.issubset(item["name"] for item in measured["joints"]):
                raise ValueError("MISSING_CAPABILITY: missing hand joint feedback")
            if tool["holding"]["mode"] == "contact" and "contact_forces_n" not in measured:
                raise ValueError("MISSING_CAPABILITY: contact mode needs measured contact_forces_n")
        return measured

    def validate_action(self, action):
        if self.kind == "gripper" and self.info["opening_width_range_valid"]:
            width = action.get("estimated_width_m")
            if width is not None and width > self.info["max_opening_width_m"]:
                raise ValueError(
                    "NO_GRASP_CANDIDATE: object exceeds available jaw opening"
                )
        if (
            self.kind == "gripper"
            and self.width_required
        ):
            width = action.get("estimated_width_m")
            if width is None or not math.isfinite(width) or width < 0:
                raise ValueError(
                    "NO_GRASP_CANDIDATE: gripper requires expected width evidence"
                )
            if (
                self.info["opening_width_range_valid"]
                and not self.info["min_opening_width_m"]
                <= width
                <= self.info["max_opening_width_m"]
            ):
                raise ValueError("NO_GRASP_CANDIDATE: object exceeds supported width")

    def command(self, stage, action, profile):
        if action["kind"] != self.kind:
            raise ValueError(
                "INVALID_PLAN: candidate tool differs from configured tool"
            )
        if self.kind == "gripper":
            tool = profile["end_effector"]
            speed = tool.get("relative_speed", 0.0)
            if stage == "CLOSE":
                effort = tool.get("relative_effort", 0.0)
                if (speed and not self.info["grip_speed_configurable"]) or (
                    effort and not self.info["grip_effort_configurable"]
                ):
                    raise ValueError(
                        "MISSING_CAPABILITY: requested relative grip setting is unsupported"
                    )
                width_required = self.width_required
                width = action.get("estimated_width_m")
                if width_required and (
                    width is None or not math.isfinite(width) or width < 0
                ):
                    raise ValueError(
                        "MISSING_CAPABILITY: this gripper requires a measured expected width"
                    )
                result = self.client.call(
                    "gripper",
                    "grip",
                    relative_speed=speed,
                    relative_effort=effort,
                    expected_object_width_valid=width_required,
                    expected_object_width_m=width if width_required else 0.0,
                )
            else:
                if speed and not self.info["open_speed_configurable"]:
                    raise ValueError(
                        "MISSING_CAPABILITY: requested open speed setting is unsupported"
                    )
                result = self.client.call("gripper", "open", relative_speed=speed)
        else:
            if stage == "PRESHAPE":
                for field, method in (
                    ("joint_speed_limits", "set_joint_speed_limits"),
                    ("joint_torque_limits", "set_joint_torque_limits"),
                ):
                    limits = profile["end_effector"].get(field, {})
                    if limits:
                        self.client.call(
                            "hand",
                            method,
                            limits=[
                                {"name": name, "value": value}
                                for name, value in limits.items()
                            ],
                        )
            key = {"PRESHAPE": "preshape", "CLOSE": "close", "RELEASE": "release"}[
                stage
            ]
            posture = action.get(
                "active_posture", action.get(key, profile["end_effector"][key])
            )
            targets = profile["end_effector"]["postures"][posture]
            # Exactly the standard hand/move_joint normalized, named-axis request.
            result = self.client.call(
                "hand",
                "move_joint",
                targets=[
                    {"name": name, "value": value} for name, value in targets.items()
                ],
            )
        self.last_action = stage
        return result

    def holding(self, state, profile):
        if self.kind == "gripper":
            # Adaptive jaws can follow the object while transporting it. Measured
            # holding and jaw motion are independent states in the standard API.
            return state.get("holding") is True
        rule = profile["end_effector"]["holding"]
        measured = {item["name"]: item["value"] for item in state["joints"]}
        if rule["mode"] == "contact":
            forces = state.get("contact_forces_n")
            if not isinstance(forces, dict) or not all(
                    type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in forces.values()):
                raise ValueError("STALE_FEEDBACK: missing or invalid hand contact measurements")
            return (
                len(forces) >= rule["minimum_contacts"]
                and sum(
                    float(force) >= rule["minimum_force_n"] for force in forces.values()
                )
                >= rule["minimum_contacts"]
            )
        # Some standard hands only report positions. Require configured obstruction
        # bands after close, never equate command acceptance with a successful grip.
        return not state["moving"] and all(
            name in measured and lower <= measured[name] <= upper
            for name, (lower, upper) in rule["joint_bands"].items()
        )

    def settled(self, state, stage, action, profile):
        if stage == "CLOSE" and action.get("completion") != "reached":
            return not state["moving"] and self.holding(state, profile)
        if self.kind == "gripper":
            stopped = not state["moving"] and state["holding"] is False
            if self.info["opening_width_range_valid"]:
                return (
                    stopped
                    and state.get("opening_width_valid") is True
                    and abs(state["opening_width_m"] - self.info["max_opening_width_m"])
                    <= profile["end_effector"].get("opening_tolerance_m", 0.002)
                )
            return stopped
        if stage == "RELEASE" and self.holding(state, profile):
            return False
        key = "preshape" if stage == "PRESHAPE" else "release"
        posture = action.get(
            "active_posture", action.get(key, profile["end_effector"][key])
        )
        targets = profile["end_effector"]["postures"][posture]
        measured = {item["name"]: item["value"] for item in state["joints"]}
        return not state["moving"] and all(
            name in measured
            and abs(measured[name] - value) <= profile["end_effector"]["tolerance"]
            for name, value in targets.items()
        )
