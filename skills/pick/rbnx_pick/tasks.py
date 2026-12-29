"""Asynchronous, capability-checked pick/place interpreter; no device-specific code."""

from copy import deepcopy
import json
import threading
import time
from uuid import uuid4
import hashlib

from .scene import Profiles, Workcell, path
from .end_effector import EndEffector
from .contracts import validate_candidate, motion_steps

ACTIVE = {"QUEUED", "RUNNING", "CANCELING"}


class Canceled(Exception):
    pass


class OutcomeUnknown(Exception):
    pass


class PickTasks:
    def __init__(self, config, client):
        self.client = client
        self.workcell = Workcell(config)
        self.base_workcell = self.workcell
        self.destination_aliases = self.workcell.config.get("destination_aliases", {})
        if not isinstance(self.destination_aliases, dict) or any(
            not isinstance(alias, str) or not alias.strip()
            or not isinstance(name, str) or name not in self.workcell.destinations
            or (alias in self.workcell.destinations and alias != name)
            for alias, name in self.destination_aliases.items()
        ):
            raise ValueError("INVALID_CONFIG: destination_aliases must map aliases to configured destinations")
        self.profiles = Profiles(config, self.workcell)
        self.tool = EndEffector(client, config)
        self.tool_id = config["end_effector_provider_id"]
        self.tool_frame = self.workcell.config.get("controlled_frame_id", "flange")
        self.tool_revision = hashlib.sha256(
            path(config["profiles_path"]).read_bytes() + self.tool_id.encode()
            + self.workcell.revision.encode()
        ).hexdigest()
        self.plan_id = ""
        self.plan_box = []
        self.active_profile = None
        self.lock = threading.RLock()
        self.operation = None
        self.carrying = None
        self.worker = None

    def _update(self, op, **fields):
        with self.lock:
            if "state" in fields:
                unknown = fields["state"] == "OUTCOME_UNKNOWN"
                fields["outcome"] = ("INDETERMINATE" if unknown else
                                     "PENDING_RESULT" if fields["state"] in ACTIVE else "CONFIRMED")
            op.update(fields, updated_at=time.time())

    def status(self, operation_id):
        with self.lock:
            op = self.operation
            if not operation_id and (op is None or op["state"] not in ACTIVE):
                return {"state": "IDLE"}
            if op is None or (operation_id and op["operation_id"] != operation_id):
                return {
                    "operation_id": operation_id,
                    "state": "OUTCOME_UNKNOWN",
                    "error": {"code": "UNKNOWN_OPERATION"},
                }
            # Executor polls the run ID for its terminal result until the next submit.
            return deepcopy(op)

    def destinations(self):
        """Expose deployment-owned names before a composed plan starts."""
        default = self.profiles.execution[self.profiles.default]
        return {
            "request_ids": {action: uuid4().hex for action in ("pick", "place", "home")},
            "frame_id": self.base_workcell.frame,
            "default_profile_id": self.profiles.default,
            "available_profile_ids": sorted(self.profiles.profiles),
            "invocation_policy": {
                "configured_pick_steps": ["pick", "place", "home"] if default["auto_place"] else ["pick"],
                "configured_place_steps": ["place"],
            },
            "automatic_actions": dict(default),
            "profile_execution": deepcopy(self.profiles.execution),
            "destinations": [
                {
                    "name": name,
                    "aliases": [alias for alias, target in self.destination_aliases.items() if target == name],
                    "release_rule": deepcopy(rule),
                }
                for name, rule in self.base_workcell.destinations.items()
            ],
        }

    def cancel(self, operation_id):
        with self.lock:
            status = self.status(operation_id)
            if status["state"] in ACTIVE:
                self._update(self.operation, state="CANCELING")
            return self.status(operation_id)

    def shutdown(self):
        self.cancel("")
        if self.worker and self.worker.is_alive():
            self.worker.join(timeout=4)

    def submit(self, kind, request_id, params):
        if len(request_id) > 128:
            raise ValueError("request_id must be at most 128 characters")
        with self.lock:
            if not request_id.strip():
                raise ValueError("INVALID_ARGUMENT: request_id required")
            if self.operation is not None and self.operation["state"] in ACTIVE:
                raise ValueError("BUSY: an operation is already running")
            key = uuid4().hex
            op = {
                "operation_id": key,
                "request_id": request_id,
                "kind": kind,
                "params": params,
                "state": "QUEUED",
                "outcome": "PENDING_RESULT",
                "stage": "PRECHECK",
                "motion_operation_id": "",
                "updated_at": time.time(),
            }
            self.operation = op
            self.worker = threading.Thread(target=self._run, args=(op,), daemon=True)
            self.worker.start()
            return {"accepted": True, **deepcopy(op)}

    def _check_cancel(self, op):
        if op["state"] == "CANCELING":
            raise Canceled()

    def _stage(self, op, value):
        with self.lock:
            self._check_cancel(op)
            history = op.setdefault("history", [])
            history.append({"stage": value, "stamp": time.time()})
            self._update(op, stage=value)

    def _run(self, op):
        try:
            with self.lock:
                self._check_cancel(op)
                self._update(op, state="RUNNING")
            result = getattr(self, f"_{op['kind']}")(op, **op["params"])
            with self.lock:
                self._check_cancel(op)
                self._update(op, state="SUCCEEDED", stage="COMPLETE", result=result)
        except Canceled:
            self._update(op, state="CANCELED")
        except OutcomeUnknown as error:
            self._update(
                op,
                state="OUTCOME_UNKNOWN",
                error={"code": "OUTCOME_UNKNOWN", "message": str(error)},
            )
        except Exception as error:
            message = str(error)
            code = message.partition(":")[0]
            self._update(
                op,
                state="FAILED",
                error={
                    "code": code if code.isupper() else "TASK_FAILED",
                    "message": message,
                },
            )

    def _inspect_arm(self):
        state = self.client.call("motion", "inspect")
        if state.get("joint_move_supported") is not True:
            raise ValueError("MISSING_CAPABILITY: named targets require joint motion")
        if not state["available"]:
            raise ValueError("MISSING_CAPABILITY: motion backend is unavailable")
        return state

    def _arm_ready(self):
        state = self._inspect_arm()
        if not state["ready"] or not state["enabled"]:
            raise ValueError(
                f"DEVICE_NOT_READY: enable the arm and verify stationary feedback {state['faults']}"
            )
        if not state.get("pose", {}).get("frame_id") or state.get("pose_valid") is False:
            raise ValueError("INVALID_STATE: no verified arm pose")
        return state["pose"]

    def _prepare_arm_for_pick(self, op):
        self._check_cancel(op)
        state = self._inspect_arm()
        if not state.get("pose_valid", bool(state.get("pose"))) or not state.get("pose", {}).get("frame_id"):
            raise ValueError("INVALID_STATE: pick requires a measured pose or model FK")
        if not state.get("pose_move_supported") or not state.get("linear_move_supported"):
            raise ValueError("MISSING_CAPABILITY: pick needs PTP and linear motion with IK, or a trajectory planner")
        if (self.active_profile["minimum_motion_check"] == "sampled_collision"
                and state.get("check_level") != "sampled_collision"):
            raise ValueError("MISSING_CAPABILITY: profile requires collision-checked paths")
        deadline = time.monotonic() + 2.0
        while state["faults"] or not state["stationary"]:
            if time.monotonic() >= deadline:
                raise ValueError(
                    "DEVICE_NOT_READY: arm must be stationary and fault-free "
                    f"(stationary={state['stationary']}, faults={state['faults']})"
                )
            self._check_cancel(op)
            time.sleep(0.1)
            state = self._inspect_arm()
        if state["enabled"]:
            if not state["ready"]:
                raise ValueError("DEVICE_NOT_READY: enabled arm is not ready")
            self._update(op, arm_enable_attempted=False)
            return state["pose"]
        if not self.active_profile["execution"]["auto_enable_arm"]:
            raise ValueError("DEVICE_NOT_READY: arm is disabled and auto_enable_arm is false")
        if not state.get("enable_supported"):
            raise ValueError("MISSING_CAPABILITY: automatic enable requires arm/enable")
        self._stage(op, "ENABLE")
        try:
            self._check_cancel(op)
            result = self.client.exchange(
                "motion",
                "ensure_ready",
                {"auto_enable": True, "timeout_s": self.active_profile["execution"]["arm_enable_timeout_s"]},
            )
        except Exception as error:
            if str(error).startswith("ENABLE_OUTCOME_UNKNOWN:"):
                raise OutcomeUnknown(str(error)) from error
            raise
        self._check_cancel(op)
        if (
            not (result["enabled"] and result["ready"] and result["stationary"])
            or result["faults"]
        ):
            raise ValueError("DEVICE_NOT_READY: arm readiness was not confirmed")
        self._update(op, arm_enable_attempted=result["enable_attempted"])
        return result["pose"]

    def _tool_state(self):
        return self.tool.state()

    def _require_tool(self):
        return self.tool.require(self.active_profile)

    def _verify_hold(self):
        deadline = time.monotonic() + 5.0
        while True:
            try:
                state = self._tool_state()
            except ValueError as error:
                if (
                    not str(error).startswith("STALE_FEEDBACK:")
                    or time.monotonic() >= deadline
                ):
                    raise
                time.sleep(0.1)
                continue
            break
        if not self.tool.holding(state, self.active_profile):
            raise OutcomeUnknown(
                "HOLD_NOT_CONFIRMED: end effector no longer confirms a stable hold"
            )
        return state

    def _check_segments(self, op, values, box, valid_until):
        self.plan_id = ""
        self.plan_box = box
        if not values:
            return "no_motion"
        response = self.client.exchange(
            "motion", "plan_motion",
            dict(segments=values, attached_box_m=box, valid_until=valid_until,
                 tool_revision=self.tool_revision, workcell_revision=self.workcell.revision),
        )
        self.plan_id = response["plan_id"]
        self.segment_index = 0
        self._update(op, plan_id=self.plan_id, check_evidence=response["evidence"])
        level = response["check_level"]
        if (
            self.active_profile["minimum_motion_check"] == "sampled_collision"
            and level != "sampled_collision"
        ):
            raise ValueError(
                "MISSING_CAPABILITY: profile requires collision-checked paths"
            )
        return level

    def _stop_arm(self):
        try:
            if self.client.call("motion", "stop")["stopped"]:
                return
        except Exception as error:
            raise OutcomeUnknown(f"STOP_UNCONFIRMED: {error}") from error
        raise OutcomeUnknown("STOP_UNCONFIRMED: verify the physical arm")

    def _move(
        self, op, stage, target, speed, *, path_type="linear", name="", holding=False, named_constraints=None
    ):
        self._stage(op, stage)
        if holding:
            self._verify_hold()
        method = "move_to_named" if name else "move_to_pose"
        payload = (
            {"speed_scale": speed, "pose_name": name}
            if name
            else {
                "speed_scale": speed,
                "pose": target,
                "path": path_type,
            }
        )
        payload.update(request_id=uuid4().hex, deadline_unix_s=time.time()+30,
                       tool_revision=self.tool_revision,
                       attached_box_m=self.plan_box if holding else [])
        if name:
            payload.update(named_constraints or {})
            payload["clearance_valid"] = "clearance" in payload
            payload.setdefault("clearance", dict(height_m=0., speed_scale=0., calibration='', relative_to_grasp=False,
                               require_downward_tool=False, vertical_tolerance_deg=0.))
        else:
            payload.update(plan_id=self.plan_id, segment_index=self.segment_index)
            self.segment_index += 1
        with self.lock:
            self._check_cancel(op)
            # The task remains cancelable while the driver acknowledges the command.
            self._update(op, motion_operation_id="", motion_request_id=payload["request_id"])
        try:
            response = self.client.exchange("motion", method, payload)
            key = response["operation_id"]
            self._update(op, motion_operation_id=key)
            deadline = time.monotonic() + self.workcell.timeout
            while time.monotonic() < deadline:
                self._check_cancel(op)
                result = self.client.exchange("motion", "status", {"operation_id": key})
                if "phase" in result:
                    if result["phase"] != op.get("motion_phase"):
                        self._update(op, motion_phase=result["phase"])
                if result.get("outcome") == "INDETERMINATE":
                    raise OutcomeUnknown(result["message"])
                if result["state"] == "SUCCEEDED":
                    self._check_cancel(op)
                    if holding:
                        self._verify_hold()
                    return result["pose"]
                if result["state"] not in ("PENDING", "RUNNING"):
                    if "diagnostics" in result:
                        self._update(op, motion_diagnostics=result["diagnostics"])
                    code = result.get("error_code") or result["state"]
                    raise RuntimeError(f"{code}: {result['message']}")
                time.sleep(0.12)
            raise RuntimeError("Motion completion timed out")
        except Canceled:
            key = op.get("motion_operation_id")
            if key:
                try:
                    final = self.client.exchange("motion", "cancel", {"operation_id": key})
                    if (final.get("outcome") != "CONFIRMED"
                            or final["state"] not in ("CANCELED", "SUCCEEDED")):
                        raise ValueError("motion cancellation not confirmed")
                except Exception as exc:
                    raise OutcomeUnknown(f"CANCEL_UNCONFIRMED: {exc}") from exc
            raise
        except Exception as error:
            self._stop_arm()
            self._update(op, stop_confirmed=True)
            if not isinstance(error, (Canceled, ValueError, OutcomeUnknown)) and not op["motion_operation_id"]:
                raise OutcomeUnknown(str(error)) from error
            raise

    def _tool_action(self, op, stage, *, holding, timeout):
        if stage == "CLOSE" and self.tool.kind == "hand":
            values = self.active_profile["end_effector"]["close_sequence"]
            for index, posture in enumerate(values):
                action = {
                    **self.action,
                    "active_posture": posture,
                    "completion": "holding" if index == len(values) - 1 else "reached",
                }
                result = self._tool_action_once(
                    op, stage, holding=holding, timeout=timeout, action=action
                )
            return result
        return self._tool_action_once(
            op, stage, holding=holding, timeout=timeout, action=self.action
        )

    def _tool_action_once(self, op, stage, *, holding, timeout, action):
        self._stage(op, stage)
        with self.lock:
            self._check_cancel(op)
        dispatched_at = time.time()
        state = {"moving": True}
        last_stale_error = None
        try:
            self.tool.command(stage, action, self.active_profile)
            deadline = time.monotonic() + timeout
            stable = 0
            previous_stamp = 0
            while time.monotonic() < deadline:
                self._check_cancel(op)
                try:
                    state = self._tool_state()
                except ValueError as error:
                    if not str(error).startswith("STALE_FEEDBACK:"):
                        raise
                    last_stale_error = error
                    time.sleep(0.12)
                    continue
                last_stale_error = None
                stamp = state["sampled_at_unix_s"]
                if stamp <= dispatched_at or stamp <= previous_stamp:
                    time.sleep(0.12)
                    continue
                previous_stamp = stamp
                if self.tool.settled(state, stage, action, self.active_profile):
                    stable += 1
                    if stable >= 3:
                        if stage == "RELEASE":
                            self.carrying = None
                        return {
                            "holding": holding,
                            "source": f"{self.tool.kind}_feedback",
                            "sampled_at_unix_s": state["sampled_at_unix_s"],
                        }
                else:
                    stable = 0
                time.sleep(0.12)
        except Exception as error:
            raise OutcomeUnknown(
                f"Tool command {stage} was issued and its final outcome requires inspection: {error}"
            ) from error
        if last_stale_error is not None:
            raise OutcomeUnknown(
                f"Tool command {stage} was issued and its final outcome requires inspection: {last_stale_error}"
            ) from last_stale_error
        code = "HOLD_NOT_CONFIRMED" if holding else "RELEASE_NOT_CONFIRMED"
        if state["moving"] or op["state"] == "CANCELING":
            raise OutcomeUnknown(f"{code}: gripper command may still be active")
        raise ValueError(f"{code}: feedback did not confirm {stage}")

    def _go_named(self, op, stage, current, name, profile):
        # Geometry/target semantics and the complete named route belong to motion.
        info = self._inspect_arm()
        if info.get("named_motion_constraints_supported") is not True:
            raise ValueError("MISSING_CAPABILITY: update arm_manipulation for joint-aware named motion and clearance constraints")
        constraints = {"minimum_motion_check": profile["minimum_motion_check"]}
        if profile["approach"]["mode"] != "direction":
            constraints["clearance"] = {
                "height_m": (profile["clearance_height_m"] if profile["localization"] == "rgbd"
                             else profile["approach_height_m"]),
                "calibration": profile.get("calibration", "default"),
                "relative_to_grasp": profile["localization"] == "planar",
                "speed_scale": profile["vertical_speed_scale"],
                "require_downward_tool": profile["require_downward_tool"],
                "vertical_tolerance_deg": profile["vertical_tolerance_deg"],
            }
        return self._move(
            op, stage, None, profile["speed_scale"], name=name,
            named_constraints=constraints,
        )

    def _completed_step(self, op, name, result):
        with self.lock:
            completed = {**op.get("completed_steps", {}), name: deepcopy(result)}
            self._update(op, completed_steps=completed)

    def _pick(self, op, object_description, profile_id):
        key, profile = self.profiles.get(profile_id)
        policy = profile["execution"]
        self._update(op, phase="PICK", automatic_actions=dict(policy))
        picked = self._pick_only(op, object_description, key)
        self._completed_step(op, "pick", picked)
        if not policy["auto_place"]:
            return {**picked, "auto_place_completed": False}

        # Placement and home never enter grasp recovery, even if a later step fails.
        self._stage(op, "AUTO_PLACE")
        placed = self._place(op, policy["default_place_destination"], key, "")
        self._stage(op, "AUTO_HOME")
        self._update(op, phase="HOME")
        homed = self._home(op, "home", profile_id=key)
        self._completed_step(op, "home", homed)
        return dict(holding="RELEASED", released=True, destination=placed["destination"],
                    evidence=placed["evidence"], final_pose=homed["final_pose"],
                    pick_result=picked, place_result=placed, home_result=homed,
                    auto_place_completed=True)

    def _pick_only(self, op, object_description, profile_id):
        key, profile = self.profiles.get(profile_id)
        self.active_profile = profile
        self.workcell = self.base_workcell
        gripper = self._require_tool()
        if self.tool.holding(gripper, profile) or gripper["moving"]:
            raise ValueError("DEVICE_NOT_READY: gripper occupied or still moving")
        self.carrying = None
        self._prepare_arm_for_pick(op)
        for attempt in range(1, profile["recovery"]["max_attempts"] + 1):
            self._update(op, attempt=attempt)
            try:
                return self._pick_attempt(op, object_description, key, profile)
            except ValueError as error:
                code = str(error).partition(":")[0]
                if (
                    attempt >= profile["recovery"]["max_attempts"]
                    or code not in profile["recovery"]["retry_on"]
                ):
                    raise
                state = self.tool.state()
                if state["moving"] or self.tool.holding(state, profile):
                    raise ValueError(
                        "RECOVERY_BLOCKED: tool is occupied or not settled"
                    ) from error
                if getattr(self, "candidate", None):
                    raise
                self._update(op, last_retry_reason=str(error))

    def _pick_attempt(self, op, object_description, key, profile):
        self.candidate = None
        detected = None
        observations = profile.get("observation_poses", [profile["observation_pose"]])
        for index, name in enumerate(observations):
            self._stage(op, "OBSERVE")
            if name:
                self._go_named(op, "OBSERVE", self._arm_ready(), name, profile)
            self._stage(op, "DETECT")
            try:
                detected = self.client.exchange(
                    "detector",
                    "detect",
                    {
                        "object_name": object_description,
                        "not_before": time.time(),
                        "require_3d": profile["localization"] == "rgbd",
                        "calibration": profile.get("calibration", "default"),
                    },
                )
                break
            except Exception as error:
                if (
                    str(error).partition(":")[0] != "TARGET_NOT_FOUND"
                    or index == len(observations) - 1
                ):
                    raise
        if detected is None:
            raise ValueError("TARGET_NOT_FOUND: no valid observation")
        self._stage(op, "PLAN")
        if not detected["detections"]:
            raise ValueError("TARGET_NOT_FOUND: no valid detection")
        info = self.tool.info
        request = dict(observation=detected["observation"], detection=detected["detections"][0],
                       profile_id=key, tool=dict(kind=self.tool.kind, tool_id=self.tool_id,
                       revision=self.tool_revision, tcp_frame_id=self.tool_frame,
                       opening_width_range_valid=info.get("opening_width_range_valid", False),
                       max_opening_width_m=info.get("max_opening_width_m", 0.)))
        candidates = self.client.exchange("planner", "plan", request)["candidates"]
        rejected = []
        candidate = None
        for item in candidates:
            validate_candidate(item, self.workcell, detected["observation"])
            if (item["tool_id"] != self.tool_id or item["tool_revision"] != self.tool_revision
                    or item["workcell_revision"] != self.workcell.revision
                    or item["object_id"] != request["detection"]["detection_id"]
                    or item["tcp_frame_id"] != self.tool_frame):
                raise ValueError(
                    "CALIBRATION_MISMATCH: candidate identity or revision mismatch"
                )
            if item["end_effector_action"]["kind"] != self.tool.kind:
                raise ValueError("MISSING_CAPABILITY: candidate end effector mismatch")
            try:
                if not item["end_effector_action"]["width_valid"]:
                    item["end_effector_action"].pop("estimated_width_m", None)
                self.tool.validate_action(item["end_effector_action"])
                level = self._check_segments(op, list(motion_steps(item["phases"])),
                                             item["attached_box_m"], item["valid_until"])
            except ValueError as error:
                if str(error).partition(":")[0] not in {
                    "PATH_UNREACHABLE", "COLLISION_RISK", "NO_IK", "NO_GRASP_CANDIDATE"
                }:
                    raise
                rejected.append(
                    {"candidate_id": item["candidate_id"], "reason": str(error)}
                )
                continue
            candidate = item
            break
        self._update(op, rejected_candidates=rejected)
        if candidate is None:
            raise ValueError(
                "NO_GRASP_CANDIDATE: no candidate has a feasible complete path"
            )
        self.candidate = candidate
        self.action = candidate["end_effector_action"]
        grasp = candidate["grasp_pose"]
        self._update(
            op,
            candidate_id=candidate["candidate_id"],
            calibration_id=candidate["calibration_id"],
            observation_id=candidate["observation_id"],
            check_level=level,
            strategy=candidate["strategy"],
            grasp_pose=grasp,
            approach_direction=candidate["approach_direction"],
        )
        evidence, final = None, self._arm_ready()
        for step in candidate["phases"]:
            stage = step["stage"]
            if stage == "PRESHAPE":
                self._tool_action(
                    op, stage, holding=False, timeout=profile["gripper_timeout_s"]
                )
            elif stage in ("PREGRASP", "APPROACH", "RETREAT"):
                final = self._move(op, stage, step["pose"], step["speed_scale"],
                                   path_type=step["path"], holding=step["attached"])
            elif stage == "CLOSE":
                if time.time() > candidate["valid_until"]:
                    raise ValueError("STALE_OBSERVATION: plan expired before close")
                evidence = self._tool_action(
                    op, stage, holding=True, timeout=profile["gripper_timeout_s"]
                )
                self.carrying = {
                    "handle_id": uuid4().hex,
                    "tool_id": self.tool_id,
                    "tool_revision": self.tool_revision,
                    "workcell_revision": self.workcell.revision,
                    "attached_box_m": candidate["attached_box_m"],
                    "evidence": evidence,
                    "object_description": object_description,
                    "pick_operation_id": op["operation_id"],
                    "profile_id": key,
                    "action": self.action,
                }
            elif stage == "VERIFY":
                self._stage(op, stage)
                self._verify_hold()
                if profile["verification"]["mode"] == "feedback_and_vision":
                    # Configure the visible object center relative to the TCP;
                    # camera viewpoint/occlusion failures never become success.
                    visual = self.client.exchange(
                        "detector",
                        "verify",
                        {
                            "object_description": object_description,
                            "tool_pose": final,
                            "object_center_tool_m": profile["verification"].get("object_center_tool_m", [0, 0, 0]),
                            "tolerance_m": profile["verification"].get(
                                "tolerance_m", 0.04
                            ),
                            "calibration": profile.get("calibration", "default"),
                        },
                    )
                    self._update(op, visual_evidence=visual)
                    if not visual["verified"]:
                        raise ValueError(
                            "VISUAL_VERIFICATION_FAILED: held object not confirmed in image"
                        )
        return {"holding": "CONFIRMED", "evidence": evidence, "final_pose": final,
                "held_object": deepcopy(self.carrying)}

    def _place(self, op, destination, profile_id, pose_json):
        key, _ = self.profiles.get(profile_id or (self.carrying or {}).get("profile_id", ""))
        self._check_cancel(op)
        self._update(op, phase="PLACE")
        placed = self._place_only(op, destination, key, pose_json)
        self._completed_step(op, "place", placed)
        return placed

    def _place_only(self, op, destination, profile_id, pose_json):
        destination = self.destination_aliases.get(destination, destination)
        _, profile = self.profiles.get(profile_id)
        self.active_profile = profile
        self.workcell = self.base_workcell
        current = self._arm_ready()
        state = self._require_tool()
        if state["moving"]:
            raise ValueError("DEVICE_NOT_READY: end effector is moving")
        if not self.tool.holding(state, profile):
            self.carrying = None
            raise ValueError("HOLD_NOT_CONFIRMED: place requires a held object")

        # Prior grasp geometry is optional; only live feedback establishes a hold.
        grasp = self.carrying if (self.carrying or {}).get("profile_id") == profile_id else {}
        self.action = grasp.get("action", {"kind": self.tool.kind})
        box = grasp.get("attached_box_m", profile.get("attached_box_m", []))
        from .protocol import empty_observation, empty_detection
        request = dict(profile_id=profile_id, destination=destination, current_pose=current,
                       release_pose=json.loads(pose_json) if pose_json else
                           dict(frame_id="", position_m=[], quaternion_xyzw=[]),
                       observation=empty_observation(), detection=empty_detection())
        if destination and destination not in self.workcell.destinations:
            if "release_offset_m" not in profile.get("placement", {}):
                raise ValueError("INVALID_CONFIG: visual placement needs placement.release_offset_m")
            self._stage(op, "DETECT_DESTINATION")
            detected = self.client.exchange("detector", "detect", dict(
                object_name=destination, not_before=time.time(),
                require_3d=profile["localization"] == "rgbd", calibration=profile.get("calibration", "default")))
            request.update(observation=detected["observation"], detection=detected["detections"][0])
        plan = self.client.exchange("planner", "plan_place", request)
        if plan["workcell_revision"] != self.workcell.revision:
            raise ValueError("PLAN_INVALIDATED: different workcell")
        phases = plan["phases"]
        level = self._check_segments(op, list(motion_steps(phases, placing=True)),
                                     box, time.time()+self.workcell.timeout)
        self._update(op, check_level=level)
        for step in phases:
            if step["stage"] == "RELEASE":
                self._verify_hold()
                evidence = self._tool_action(op, "RELEASE", holding=False, timeout=profile["gripper_timeout_s"])
                self._update(op, release_evidence=dict(released=True, destination=destination,
                                                       evidence=evidence, pose=current))
            else:
                current = self._move(op, step["stage"], step["pose"], step["speed_scale"],
                                     path_type=step["path"], holding=step["attached"])
        return dict(released=True, destination=destination, evidence=evidence, final_pose=current)

    def _home(self, op, pose_name, profile_id=""):
        _, profile = self.profiles.get(profile_id)
        self.active_profile = profile
        self.workcell = self.base_workcell
        current = self._arm_ready()
        jaw = self._tool_state()
        holding = self.tool.holding(jaw, profile)
        if jaw["moving"]:
            raise ValueError(
                "DEVICE_NOT_READY: end effector is moving; home requires stationary feedback"
            )
        if holding:
            raise ValueError("HOME_WITH_OBJECT_DISABLED: place the held object before returning home")
        self.carrying = None
        final = self._go_named(op, "HOME", current, pose_name or "home", profile)
        return {"final_pose": final, "holding": holding}
