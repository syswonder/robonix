"""Model/trajectory and explicitly limited native motion backends."""

from collections import OrderedDict
from uuid import uuid4
import threading
import time
from copy import deepcopy

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import finite_vector
from .scene import Workcell, bounded, near, pose_at, downward

# After a native motion reports SUCCEEDED, feedback can briefly lag the final
# settled state; keep rechecking arrival until this deadline before failing.
ARRIVAL_SETTLE_TIMEOUT_S = 0.5


class ArmManipulation:
    def __init__(self, config, client):
        self.workcell = Workcell(config)
        self.client = client
        self.fk_model = None
        self.model_description = None
        self.targets = OrderedDict()
        self.plans = OrderedDict()
        self.requests = {}
        self.active_motion = None
        self.journal = None
        if config.get("motion_state_path"):
            from .scene import path
            import json
            self.journal = path(config["motion_state_path"])
            if self.journal.exists():
                for key, entry in json.loads(self.journal.read_text()).items():
                    self.requests[key] = ((entry[0][0], entry[0][1]), entry[1])
        self.pending_reconciliation = False
        self.lock = threading.RLock()
        self.named_active = None
        self.stopping = threading.Event()
        self.worker = threading.Thread(target=self._drive_sequences, daemon=True, name="arm-sequences")
        self.joint_tolerance = bounded(
            self.workcell.config.get("joint_tolerance_rad", float(np.radians(0.5))),
            1e-5,
            0.2,
            "joint_tolerance_rad",
        )
        self.worker.start()

    def _drive_sequences(self):
        while not self.stopping.wait(0.1):
            self.tick()

    def tick(self):
        with self.lock:
            if self.active_motion:
                try:
                    self._status({"operation_id": self.active_motion})
                except Exception:
                    self.pending_reconciliation = True
            key = self.named_active
            if key and self.targets[key]["state"] == "RUNNING":
                try:
                    result = self._named_status(key, self.targets[key])
                    self.targets[key].update(last_status=result, state=result["state"])
                except Exception as error:
                    self.targets[key].update(state="OUTCOME_UNKNOWN", message=str(error))

    def close(self):
        self.stopping.set()
        self.worker.join(timeout=3)

    def _measured(self):
        state = self.client.call("arm", "state_snapshot")
        if not state.get("pose") and self.workcell.config["motion_backend"] == "model_trajectory":
            if self.fk_model is None:
                self.fk_model = self._model()
            if state.get("joint_names", self.fk_model.names) != self.fk_model.names:
                raise ValueError("JOINT_SET_MISMATCH: feedback and kinematic model order differ")
            joints = finite_vector(state["joints_rad"], len(self.fk_model.names), "measured joints")
            state = dict(state, pose=self.fk_model.fk(joints), pose_source="model_fk")
        return state

    def inspect(self):
        with self.lock:
            return self._inspect()

    def _inspect(self):
        capabilities = self.client.call("arm", "arm_capabilities")
        frame = self.workcell.config.get("controlled_frame_id", "flange")
        if capabilities.get("controlled_frame_id", frame) != frame:
            raise ValueError("FRAME_MISMATCH: arm controlled_frame_id differs from workcell")
        if capabilities["frame_id"] != self.workcell.frame:
            raise ValueError("FRAME_MISMATCH: arm base frame differs from workcell")
        state = self._measured()
        backend = self.workcell.config["motion_backend"]
        available = (
            backend == "native_pose"
            and self.workcell.config.get("allow_native_pose") is True
            and capabilities.get("stop")
            and capabilities.get("native_joint_move") is True
            and capabilities["frame_id"] == self.workcell.frame
        )
        model_available = (
            backend == "model_trajectory"
            and capabilities.get("execute_trajectory") is True
            and capabilities.get("stop") is True
            and capabilities.get("frame_id") == self.workcell.frame
        )
        if model_available and self.fk_model is None:
            self.fk_model = self._model()
        available = bool(available or model_available)
        native_cartesian = bool(available and backend == "native_pose"
                                and capabilities.get("solve_ik", True))
        pose_available = bool(state.get("pose"))
        if available:
            # Validate even a later home goal before auto-enable or a clearance lift.
            for name in self.workcell.config["named_poses"]:
                values = self._named_target(name, state)["joints_rad"]
                if any(not lo <= q <= hi for q, lo, hi in zip(
                        values, capabilities.get("lower_limits_rad", []), capabilities.get("upper_limits_rad", []))):
                    raise ValueError(f"JOINT_LIMIT: {name} outside arm/info limits")
        return {
            **state,
            "motion_backend": backend,
            "named_motion_constraints_supported": True,
            "available": available,
            "enable_supported": capabilities.get("ensure_enabled") is True,
            "pose_move_supported": model_available or (native_cartesian and capabilities.get("native_pose_move") is True),
            "linear_move_supported": model_available or (native_cartesian and capabilities.get("native_linear_move") is True),
            "joint_move_supported": available,
            "pose_valid": pose_available,
            "pose_source": state.get("pose_source", "device" if pose_available else "unavailable"),
            "check_level": "sampled_collision"
            if model_available
            else "endpoint_only"
            if available
            else "unavailable",
        }

    def ensure_ready(self, request):
        """Optionally enable once, then verify fresh ready/stationary feedback."""
        auto_enable = request.get("auto_enable", False)
        if type(auto_enable) is not bool:
            raise ValueError("INVALID_CONFIG: auto_enable must be boolean")
        timeout = bounded(request.get("timeout_s", 10.0), 0.1, 60, "enable timeout")
        with self.lock:
            state = self.inspect()
            if not state["available"]:
                raise ValueError("MISSING_CAPABILITY: motion backend is unavailable")
            if state["faults"] or not state["stationary"]:
                raise ValueError(
                    f"DEVICE_NOT_READY: enable requires a stationary, fault-free arm: {state['faults']}"
                )
            if state["enabled"]:
                if not state["ready"]:
                    raise ValueError("DEVICE_NOT_READY: enabled arm is not ready")
                return {**state, "enable_attempted": False}
            if not auto_enable:
                raise ValueError(
                    "DEVICE_NOT_READY: arm is disabled; automatic enable is off"
                )
            if not state["enable_supported"]:
                raise ValueError(
                    "MISSING_CAPABILITY: arm does not advertise optional arm/enable"
                )
            deadline = time.monotonic() + timeout
            try:
                self.client.call("arm", "ensure_enabled")
            except ValueError:
                # A semantic rejection is definitive; never replay it here.
                raise
            except Exception as error:
                raise ValueError(
                    f"ENABLE_OUTCOME_UNKNOWN: enable request was not confirmed: {error}"
                ) from error
            while True:
                try:
                    state = self.inspect()
                except Exception as error:
                    raise ValueError(
                        f"ENABLE_OUTCOME_UNKNOWN: cannot verify enabled feedback: {error}"
                    ) from error
                if not state["available"] or state["faults"]:
                    raise ValueError(
                        f"DEVICE_NOT_READY: arm is not ready after enable: {state['faults']}"
                    )
                if state["enabled"] and state["ready"] and state["stationary"]:
                    if time.monotonic() > deadline:
                        raise ValueError(
                            "ENABLE_TIMEOUT: arm readiness was confirmed after the configured enable budget"
                        )
                    return {**state, "enable_attempted": True}
                if time.monotonic() >= deadline:
                    raise ValueError(
                        "ENABLE_OUTCOME_UNKNOWN: enable was issued but ready feedback was not confirmed before timeout"
                    )
                time.sleep(0.1)

    def _model(self, attached_box_m=None):
        from .robot_model import ModelPlanner, load_model

        if self.model_description is None:
            self.model_description = load_model(self.workcell)
        description = self.model_description
        adapter = getattr(self.client, "arm_protocol", None)
        if adapter is not None and adapter.info is not None:
            info = adapter.info
            if description["joint_names"] != info["joint_names"]:
                raise ValueError("JOINT_SET_MISMATCH: robot_model must use arm/info order")
            for key in ("base_frame_id", "controlled_frame_id"):
                if description.get(key, info[key]) != info[key]:
                    raise ValueError("FRAME_MISMATCH: model and arm disagree on " + key)
        if attached_box_m:
            description = dict(description, attached_box_m=attached_box_m)
        return ModelPlanner(description, self.workcell)

    def _require_ready(self):
        if self.pending_reconciliation:
            raise ValueError("STOP_UNCONFIRMED: reconcile arm before continuing")
        if self.active_motion:
            status = self._status({"operation_id": self.active_motion})
            if status["state"] != "SUCCEEDED":
                raise ValueError("BUSY: previous motion not confirmed")
        if self.named_active:
            raise ValueError(
                "BUSY: a named motion owns the arm; inspect status or cancel it"
            )
        state = self.inspect()
        if not state["available"]:
            raise ValueError(
                "MISSING_CAPABILITY: configured motion backend is unavailable"
            )
        if not state["enabled"] or not state["ready"]:
            raise ValueError(
                f"DEVICE_NOT_READY: enabled={state['enabled']}, faults={state['faults']}"
            )
        return state

    def _check_pose(self, value):
        value = self.workcell.validate_pose(value)
        self.client.exchange("arm", "check_pose", {"pose": value})
        return value

    def plan_motion(self, request):
        with self.lock:
            state = self._require_ready()
            steps = request.get("segments") or [{"pose": p, "path": "free"} for p in request.get("poses", [])]
            if not 1 <= len(steps) <= 65:
                raise ValueError("INVALID_PLAN: expected 1..65 segments")
            revision = request.get("workcell_revision")
            if revision and revision != self.workcell.revision:
                raise ValueError("PLAN_INVALIDATED: workcell revision changed")
            model = state["motion_backend"] == "model_trajectory"
            start = state["joints_rad"]
            pose = state.get("pose")
            planned = []
            box = request.get("attached_box_m", [])
            valid_until = request.get("valid_until") or time.time() + self.workcell.timeout
            if not np.isfinite(valid_until) or valid_until <= time.time():
                raise ValueError("STALE_OBSERVATION: plan expired")
            for item in steps:
                if item["path"] not in ("free", "linear") or not state["pose_move_supported"]:
                    raise ValueError("MISSING_CAPABILITY: requested pose path unsupported")
                if item["path"] == "linear" and not state["linear_move_supported"]:
                    raise ValueError("MISSING_CAPABILITY: linear path unsupported")
                attached = bool(item.get("attached"))
                if model and attached and not box:
                    raise ValueError("MISSING_CAPABILITY: collision checking requires attached_box_m")
                step = dict(target=deepcopy(item), start_pose=pose, joints=start)
                if model:
                    planner = self._model(box if attached else None)
                    route = planner.plan(start, [item])
                    step.update(route=route)
                    start = route[-1]
                else:
                    self._check_pose(item["pose"])
                pose = item["pose"]
                planned.append(step)
            key = uuid4().hex
            self.plans[key] = dict(steps=planned, index=0, expires=valid_until,
                                   revision=revision, tool=request.get("tool_revision"), box=box)
            if len(self.plans) > 128:
                self.plans.popitem(last=False)
            evidence = [{"check": "endpoint_ik", "result": "PASS", "scope": "all_segments"},
                        {"check": "sampled_collision", "result": "PASS" if model else "UNKNOWN",
                         "scope": "planned_path" if model else "controller_internal"}]
            return dict(plan_id=key, check_level=state["check_level"], poses_checked=len(steps),
                        joint_waypoints=sum(len(s.get("route", [])) for s in planned), evidence=evidence)

    def _consume_segment(self, request, state):
        plan = self.plans.get(request["plan_id"])
        index = request["segment_index"]
        if not plan or index != plan["index"] or index >= len(plan["steps"]):
            raise ValueError("PLAN_INVALIDATED: missing or already used segment")
        step = plan["steps"][index]
        target = step["target"]
        if (request["pose"] != target["pose"] or request["path"] != target["path"]
                or request["speed_scale"] != target["speed_scale"]
                or request.get("tool_revision") != plan["tool"]
                or request.get("attached_box_m", []) != (plan["box"] if target["attached"] else [])):
            raise ValueError("PLAN_INVALIDATED: segment or tool changed")
        if target["stage"] != "RETREAT" and time.time() > plan["expires"]:
            raise ValueError("PLAN_INVALIDATED: expired target")
        if "route" in step:
            valid_start = self._matches(state, {"joints_rad": step["joints"]})
        else:
            valid_start = step["start_pose"] and self._matches(state, {"pose": step["start_pose"]})
        if not valid_start:
            raise ValueError("PLAN_INVALIDATED: measured start changed")
        plan["index"] += 1
        return step

    def _start(self, method, payload, target):
        bounded(payload["speed_scale"], 0.01, self.workcell.max_speed, "speed_scale")
        response = self.client.exchange("arm", method, payload)
        operation_id = self.active_motion = response["run_id"]
        self.targets[operation_id] = {
            **target,
            "backend": self.workcell.config["motion_backend"],
        }
        if len(self.targets) > 128:
            self.targets.popitem(last=False)
        return {
            "operation_id": operation_id,
            "state": response["state"],
            "check_level": "sampled_collision"
            if self.workcell.config["motion_backend"] == "model_trajectory"
            else "endpoint_only",
        }

    def _execute(self, planner, route, speed, target):
        trajectory = planner.trajectory(route, speed)
        return self._start(
            "execute_trajectory",
            {"trajectory": trajectory, "speed_scale": speed},
            target,
        )

    def move_to_pose(self, request):
        with self.lock:
            state = self._require_ready()
            path = request["path"]
            if not state["pose_move_supported"] or (path == "linear" and not state["linear_move_supported"]):
                raise ValueError("MISSING_CAPABILITY: requested Cartesian path is unsupported")
            if path not in ("free", "linear"):
                raise ValueError("Unknown path type")
            if path == "linear":
                self.workcell.validate_pose(state["pose"])
            target = self.workcell.validate_pose(request["pose"])
            step = self._consume_segment(request, state) if request.get("plan_id") else None
            if self.workcell.config["motion_backend"] == "model_trajectory":
                planner = self._model(request.get("attached_box_m"))
                route = step["route"] if step else planner.plan(
                    state["joints_rad"], [{"pose": target, "path": path}]
                )
                return self._execute(
                    planner, route, request["speed_scale"], {"pose": target}
                )
            self._check_pose(target)
            payload = {
                "pose": target,
                "path": path,
                "speed_scale": request["speed_scale"],
            }
            return self._start("native_move_pose", payload, {"pose": target})

    def move_to_joints(self, request):
        with self.lock:
            current = self._require_ready()
            joints = finite_vector(
                request["joints_rad"], len(current["joints_rad"]), "joints_rad"
            ).tolist()
            if self.workcell.config["motion_backend"] == "model_trajectory":
                planner = self._model(request.get('attached_box_m'))
                start = np.asarray(current["joints_rad"])
                route = [start, *planner.joint_path(start, np.asarray(joints))]
                return self._execute(
                    planner, route, request["speed_scale"], {"joints_rad": joints}
                )
            return self._start(
                "native_move_joints",
                {"joints_rad": joints, "speed_scale": request["speed_scale"]},
                {"joints_rad": joints},
            )

    def _named_target(self, name, current):
        joints = self.workcell.named_joints(name)
        entry = self.workcell.config["named_poses"][name]
        if not isinstance(joints, list) or not joints:
            raise ValueError(f"INVALID_CONFIG: {name} requires joints_rad")
        names = entry.get("joint_names") if isinstance(entry, dict) else self.workcell.ready_joint_names
        if names is not None:
            expected = current.get("joint_names")
            if (not expected or not isinstance(names, list) or len(names) != len(joints)
                    or len(set(names)) != len(names) or set(names) != set(expected)):
                raise ValueError("JOINT_SET_MISMATCH: named goal and arm differ")
            values = dict(zip(names, joints))
            joints = [values[n] for n in expected]
        values = finite_vector(joints, len(current["joints_rad"]), f"{name}.joints_rad")
        return {"joints_rad": values.tolist()}

    def _matches(self, measured, target):
        if "joints_rad" in target:
            actual = finite_vector(
                measured["joints_rad"], len(target["joints_rad"]), "measured joints_rad"
            )
            return bool(
                np.max(np.abs(actual - target["joints_rad"])) <= self.joint_tolerance
            )
        return bool(measured.get("pose")) and near(
            measured["pose"],
            target["pose"],
            self.workcell.distance,
            self.workcell.angle,
        )

    def move_to_named(self, request):
        """Own clearance planning and target semantics; a joint goal never needs IK."""
        with self.lock:
            current = self._require_ready()
            if current["faults"] or not current["stationary"]:
                raise ValueError(
                    "DEVICE_NOT_READY: named motion requires a stationary, fault-free arm"
                )
            speed = bounded(
                request["speed_scale"], 0.01, self.workcell.max_speed, "speed_scale"
            )
            minimum = request.get("minimum_motion_check", "endpoint_only")
            if minimum not in ("endpoint_only", "sampled_collision"):
                raise ValueError("INVALID_CONFIG: invalid minimum_motion_check")
            model = self.workcell.config["motion_backend"] == "model_trajectory"
            if minimum == "sampled_collision" and not model:
                raise ValueError(
                    "MISSING_CAPABILITY: named motion requires collision-checked paths"
                )
            target = self._named_target(request["pose_name"], current)
            reached = self._matches(current, target)
            # Validate constraints even for an already-reached target.
            constraint = request.get("clearance")
            clearance_speed = speed
            raised = None
            if constraint is not None:
                if not current.get("pose"):
                    raise ValueError("INVALID_STATE: clearance requires measured pose or model FK")
                height = constraint["height_m"]
                if constraint.get("relative_to_grasp"):
                    plane = self.workcell.calibrated(constraint).grasp_z
                    if plane is None:
                        raise ValueError("INVALID_CONFIG: relative clearance requires a grasp plane")
                    height += plane
                height = bounded(
                    height,
                    self.workcell.lower[2],
                    self.workcell.upper[2],
                    "clearance.height_m",
                )
                clearance_speed = bounded(
                    constraint.get("speed_scale", speed),
                    0.01,
                    self.workcell.max_speed,
                    "clearance.speed_scale",
                )
                require_downward = constraint.get("require_downward_tool", False)
                if type(require_downward) is not bool:
                    raise ValueError(
                        "INVALID_CONFIG: require_downward_tool must be boolean"
                    )
                tolerance = bounded(
                    constraint.get("vertical_tolerance_deg", 2.0),
                    0.1,
                    90,
                    "vertical_tolerance_deg",
                )
                if (
                    not reached
                    and current["pose"]["position_m"][2]
                    < height - self.workcell.distance
                ):
                    if require_downward and not downward(current["pose"], tolerance):
                        raise ValueError(
                            "DEVICE_NOT_READY: low TCP is tilted; clear the workcell before continuing"
                        )
                    raised = self.workcell.validate_pose(
                        pose_at(current["pose"], z=height)
                    )
            if reached:
                if model:
                    planner = self._model(request.get('attached_box_m'))
                    if planner.collision(np.asarray(current["joints_rad"], float)):
                        raise ValueError(
                            "COLLISION_RISK: current named goal is in collision"
                        )
                    self.workcell.validate_pose(
                        planner.fk(np.asarray(current["joints_rad"], float))
                    )
                key = uuid4().hex
                self.targets[key] = {
                    **target,
                    "backend": "named_sequence",
                    "state": "SUCCEEDED",
                    "steps": [],
                    "index": 0,
                    "check_level": current["check_level"],
                    "last_status": {"pose": current.get("pose"), "check_level": current["check_level"]},
                }
                if len(self.targets) > 128:
                    self.targets.popitem(last=False)
                return {
                    "operation_id": key,
                    "state": "SUCCEEDED",
                    "check_level": current["check_level"],
                }
            if model:
                planner = self._model(request.get('attached_box_m'))
                start = np.asarray(current["joints_rad"], float)
                if raised is not None:
                    route = planner.plan(start, [{"pose": raised, "path": "linear"}])
                else:
                    route = [start]
                goal = np.asarray(target["joints_rad"], float)
                self.workcell.validate_pose(planner.fk(goal))
                route.extend(planner.joint_path(np.asarray(route[-1]), goal))
                # One trajectory retains sampled collision checking, also with a singular joint goal.
                return self._execute(
                    planner,
                    route,
                    min(speed, clearance_speed) if raised is not None else speed,
                    target,
                )
            # Native checking is endpoint-only: check ONLY Cartesian segments with IK.
            steps = []
            if raised is not None:
                if not current["linear_move_supported"]:
                    raise ValueError("MISSING_CAPABILITY: clearance requires a linear path")
                self._check_pose(raised)
                steps.append(
                    {
                        "method": "native_move_pose",
                        "payload": {
                            "pose": raised,
                            "path": "linear",
                            "speed_scale": clearance_speed,
                        },
                        "target": {"pose": raised},
                        "phase": "CLEARANCE",
                    }
                )
            steps.append(
                {
                    "method": "native_move_joints",
                    "payload": {**target, "speed_scale": speed},
                    "target": target,
                    "phase": "NAMED_JOINTS",
                }
            )
            key = uuid4().hex
            self.targets[key] = {
                **target,
                "backend": "named_sequence",
                "state": "RUNNING",
                "steps": steps,
                "index": 0,
            }
            if len(self.targets) > 128:
                self.targets.popitem(last=False)
            self.named_active = key
            try:
                self._named_start_step(self.targets[key])
            except Exception:
                self.targets[key]["state"] = "OUTCOME_UNKNOWN"
                raise
            return {
                "operation_id": key,
                "state": "RUNNING",
                "check_level": "endpoint_only",
            }

    def _named_start_step(self, item):
        actual = self.inspect()
        if (
            not (
                actual["available"]
                and actual["enabled"]
                and actual["ready"]
                and actual["stationary"]
            )
            or actual["faults"]
        ):
            raise ValueError(
                "DEVICE_NOT_READY: arm is not ready for the next named segment"
            )
        step = item["steps"][item["index"]]
        item.pop("child_id", None)
        response = self.client.exchange("arm", step["method"], step["payload"])
        item["child_id"] = response["run_id"]

    def _named_status(self, key, item):
        if item["state"] == "RUNNING":
            try:
                child = self.client.exchange(
                    "arm", "native_motion_status", {"operation_id": item["child_id"]}
                )
                state = {
                    "UNKNOWN": "OUTCOME_UNKNOWN",
                    "NOT_FOUND": "OUTCOME_UNKNOWN",
                }.get(child["state"], child["state"])
                if state == "SUCCEEDED":
                    actual = self._measured()
                    step = item["steps"][item["index"]]
                    if not (
                        self._matches(actual, step["target"])
                        and actual["stationary"]
                        and actual["ready"]
                        and not actual["faults"]
                    ):
                        item.update(
                            state="FAILED",
                            message="Named segment failed measured arrival/idle check",
                        )
                    elif item["index"] + 1 == len(item["steps"]):
                        item.update(state="SUCCEEDED")
                    else:
                        item["index"] += 1
                        self._named_start_step(item)
                elif state not in ("PENDING", "RUNNING"):
                    item.update(state=state, message=child.get("message", ""))
                    for field in ("error_code", "diagnostics"):
                        if field in child:
                            item[field] = child[field]
            except Exception:
                item.update(
                    state="OUTCOME_UNKNOWN",
                    message="Named segment status/dispatch could not be confirmed",
                )
                raise
            if item["state"] == "SUCCEEDED":
                self.named_active = None
        result = {
            "operation_id": key,
            "state": item["state"],
            "message": item.get("message", ""),
            "check_level": item.get("check_level", "endpoint_only"),
        }
        if item["steps"]:
            result["phase"] = item["steps"][item["index"]]["phase"]
        for field in ("error_code", "diagnostics"):
            if field in item:
                result[field] = item[field]
        if item["state"] == "SUCCEEDED":
            actual = self._measured()
            if not (
                self._matches(actual, item)
                and actual["stationary"]
                and actual["ready"]
                and not actual["faults"]
            ):
                result.update(
                    state="FAILED",
                    message="Named goal failed final measured arrival check",
                )
            if actual.get("pose"):
                result["pose"] = actual["pose"]
        return result

    def status(self, request):
        with self.lock:
            return self._status(request)

    def _arrival_ok(self, measured, target):
        return bool(
            self._matches(measured, target)
            and measured["stationary"]
            and measured["ready"]
            and not measured["faults"]
        )

    def _arrival_failure_message(self, measured, target):
        details = []
        if not self._matches(measured, target):
            if "joints_rad" in target:
                actual = finite_vector(
                    measured["joints_rad"],
                    len(target["joints_rad"]),
                    "measured joints_rad",
                )
                error_deg = np.degrees(
                    np.max(
                        np.abs(actual - np.asarray(target["joints_rad"], float))
                    )
                )
                details.append(f"joint_error={error_deg:.2f}deg")
            elif measured.get("pose"):
                left = measured["pose"]
                right = target["pose"]
                offset = np.linalg.norm(
                    np.asarray(left["position_m"], float)
                    - np.asarray(right["position_m"], float)
                )
                relative = Rotation.from_quat(
                    left["quaternion_xyzw"]
                ).inv() * Rotation.from_quat(right["quaternion_xyzw"])
                details.append(
                    f"pose_error={offset * 1000:.2f}mm/"
                    f"{np.degrees(relative.magnitude()):.2f}deg"
                )
            else:
                details.append("pose unavailable")
        if not measured.get("stationary"):
            details.append("stationary=False")
        if not measured.get("ready"):
            details.append("ready=False")
        if measured.get("faults"):
            details.append(
                "faults=" + "; ".join(str(f) for f in measured["faults"])
            )
        message = "Arrival failed the measured pose or idle check"
        if details:
            message += f" ({', '.join(details)})"
        return message

    def _status(self, request, *, allow_settle=True):
        key = request["operation_id"]
        with self.lock:
            target = self.targets.get(key)
        if target is None:
            return {
                "operation_id": key,
                "state": "OUTCOME_UNKNOWN",
                "message": "Motion ID unavailable",
            }
        if target["backend"] == "named_sequence":
            result = deepcopy(target.get("last_status", {}))
            result.update(operation_id=key, state=target["state"], message=target.get("message", ""))
            if target["steps"]:
                result["phase"] = target["steps"][target["index"]]["phase"]
            return result
        if "terminal_result" in target:
            return deepcopy(target["terminal_result"])
        method = (
            "trajectory_status"
            if target["backend"] == "model_trajectory"
            else "native_motion_status"
        )
        raw = self.client.exchange("arm", method, {"operation_id": key})
        state = {"UNKNOWN": "OUTCOME_UNKNOWN", "NOT_FOUND": "OUTCOME_UNKNOWN"}.get(
            raw["state"], raw["state"]
        )
        result = {
            "operation_id": key,
            "state": state,
            "message": raw.get("message", ""),
        }
        for field in ("error_code", "diagnostics"):
            if field in raw:
                result[field] = raw[field]
        if state != "SUCCEEDED":
            if state not in ("PENDING", "RUNNING", "CANCELING"):
                target.pop("settle_deadline", None)
                target["terminal_result"] = deepcopy(result)
                self.pending_reconciliation = True
            return result
        measured = self._measured()
        accepted = self._arrival_ok(measured, target)
        if measured.get("pose"):
            result["pose"] = measured["pose"]
        if (
            not accepted
            and allow_settle
            and not measured["faults"]
            and measured.get("enabled", True)
        ):
            now = time.monotonic()
            deadline = target.get("settle_deadline")
            if deadline is None:
                deadline = now + ARRIVAL_SETTLE_TIMEOUT_S
                target["settle_deadline"] = deadline
            if now < deadline:
                result.update(
                    state="RUNNING",
                    message="Waiting for arm arrival to settle",
                )
                return result
        target.pop("settle_deadline", None)
        if not accepted:
            result.update(
                state="FAILED",
                message=self._arrival_failure_message(measured, target),
            )
            self.pending_reconciliation = True
        target["terminal_result"] = deepcopy(result)
        if self.active_motion == key and result["state"] == "SUCCEEDED":
            self.active_motion = None
        return result

    def stop(self):
        with self.lock:
            if self.named_active:
                self.targets[self.named_active].update(
                    state="CANCELING",
                    message="Stop requested; no further named segments",
                )
            result = self.client.call("arm", "stop_motion")
            actual = self.client.call("arm", "state_snapshot")
            stopped = bool(result["stopped"] and actual["stationary"])
            if stopped:
                self.pending_reconciliation = False
                if self.active_motion:
                    key = self.active_motion
                    self.targets[key].pop("settle_deadline", None)
                    self.targets[key].setdefault("terminal_result", dict(operation_id=key, state="CANCELED",
                        message="Stop confirmed; original execution result may be unknown"))
                    self.active_motion = None
            if stopped and self.named_active:
                self.targets[self.named_active].update(
                    state="CANCELED",
                    message="Named motion explicitly stopped; no further segments",
                )
                self.named_active = None
            return {"stopped": stopped, **({"pose": actual["pose"]} if actual.get("pose") else {})}

    def _cancel_owned(self, key, item):
        named = item["backend"] == "named_sequence"
        if named:
            # Freeze the sequence before querying the active child.
            item.update(state="CANCELING")
        child = item.get("child_id") if named else key
        if not child:
            raise ValueError("OUTCOME_UNKNOWN: no confirmed run to cancel")
        result = self.client.exchange("arm", "cancel_motion", {"operation_id": child})
        family = "trajectory_status" if item["backend"] == "model_trajectory" else "native_motion_status"
        final = self.client.exchange("arm", family, {"operation_id": child})
        if (not result.get("accepted") or not result.get("stopped")
                or final["state"] not in ("SUCCEEDED", "CANCELED", "FAILED", "TIMEOUT")
                or not self.client.call("arm", "state_snapshot")["stationary"]):
            raise ValueError("STOP_UNCONFIRMED: scoped cancellation requires reconciliation")
        if named:
            # A completed lift still leaves a canceled route, not a completed home.
            if final["state"] == "SUCCEEDED" and item["index"] + 1 == len(item["steps"]):
                item.update(state="SUCCEEDED")
                item["last_status"] = self._named_status(key, item)
                item["state"] = item["last_status"]["state"]
            else:
                item.update(state="CANCELED" if final["state"] == "SUCCEEDED" else final["state"])
            self.named_active = None
        elif final["state"] == "SUCCEEDED":
            return self._status({"operation_id": key}, allow_settle=False)
        else:
            item["terminal_result"] = dict(operation_id=key, state=final["state"])
            self.active_motion = None
        return self._status({"operation_id": key})

    def cancel(self, request):
        with self.lock:
            key = request["operation_id"]
            item = self.targets.get(key)
            if not item or key not in (self.active_motion, self.named_active):
                return self.status(request)
            if getattr(self.client, "arm_protocol", None) is not None:
                return self._cancel_owned(key, item)
            # Cancel must not poll/advance a completed clearance into the next move.
            if (
                item
                and item["backend"] == "named_sequence"
                and item["state"]
                in ("RUNNING", "OUTCOME_UNKNOWN", "FAILED", "CANCELING")
            ):
                if not self.stop()["stopped"]:
                    raise ValueError(
                        "STOP_UNCONFIRMED: named motion stop was not verified"
                    )
                item.update(
                    state="CANCELED",
                    message="Named motion canceled; no further segments",
                )
                return self.status(request)
            status = self.status(request)
            if status["state"] in ("PENDING", "RUNNING"):
                self.stop()
                return self.status(request)
            return status
