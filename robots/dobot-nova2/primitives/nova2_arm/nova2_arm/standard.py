"""Typed device protocol. Only this module knows controller units."""
import hashlib
import json
import math
import threading
import time
import os
from pathlib import Path
from uuid import uuid4

from .pick_adapter import PickArm


class StandardArm:
    def __init__(self, controller):
        self.controller = controller
        self.arm = PickArm(controller)
        self.instance = uuid4().hex
        self.names = [f"joint_{i}" for i in range(1, 7)]
        self.lock = threading.RLock()
        self.requests = {}
        self.journal = Path(controller.config.get("request_journal_path", "rbnx-boot/arm-requests.json"))
        if self.journal.exists():
            self.requests = json.loads(self.journal.read_text())
            for entry in self.requests.values():
                if entry.get("outcome") != "CONFIRMED":
                    entry.update(run_id="", state="FAILED", outcome="INDETERMINATE")

    def _save(self):
        self.journal.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.journal.with_suffix(".tmp")
        with temporary.open("w") as stream:
            json.dump(self.requests, stream, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(self.journal)

    def info(self, request):
        limits = self.controller._limits
        metadata = dict(base_frame_id="base", controlled_frame_id="flange", joint_names=list(self.names),
                    lower_limits_rad=[math.radians(v[0]) for v in limits],
                    upper_limits_rad=[math.radians(v[1]) for v in limits],
                    operations=["move_pose", "move_joints", "stop", "enable", "solve_ik"],
                    path_types=["CONTROLLER_PTP", "CARTESIAN_LINEAR"], enable_policy="REQUIRED")
        settings = {key: self.controller.config.get(key) for key in (
            "protocol", "default_velocity_percent", "max_velocity_percent", "acceleration_percent", "pick_trial"
        )}
        encoded = json.dumps([metadata, settings], sort_keys=True, allow_nan=False).encode()
        return dict(metadata, instance_id=self.instance, configuration_revision=hashlib.sha256(encoded).hexdigest())

    def get_state(self, request):
        started = time.time()
        raw = self.controller.state()
        age = raw["feedback_age_s"]
        faults = list(raw["dashboard_errors"])
        faults += [str(raw[k]) for k in ("fault",) if raw[k]]
        faults += [k for k in ("error", "collision", "paused") if raw[k]]
        faults += [f"{k} channel unavailable" for k, v in raw.get("control_connections", {}).items() if v["broken"]]
        valid = "pose_mm_deg" in raw and "quaternion_xyzw" in raw
        external = not faults and raw["mode"] in (4, 5, 7)
        if raw["feedback_user"] != 0 or raw["feedback_tool"] != 0:
            faults.append("FRAME_MISMATCH: expected User0/Tool0")
            external = False
        return dict(instance_id=self.instance, sampled_at_unix_s=started-age,
                    control_source="EXTERNAL" if external else "UNKNOWN",
                    drive_state="ENABLED" if raw["enabled"] else "DISABLED",
                    motion_state="EXECUTING" if raw["running"] or max(map(abs, raw["joint_velocity_deg_s"])) > .5 else "IDLE",
                    fault_state="PRESENT" if faults else "CLEAR", faults=faults,
                    frame_id="base", controlled_frame_id="flange", pose_valid=valid,
                    position_m=[v/1000 for v in raw.get("pose_mm_deg", [])[:3]],
                    quaternion_xyzw=raw.get("quaternion_xyzw", []), joint_names=self.names,
                    positions_rad=[math.radians(v) for v in raw["joints_deg"]],
                    velocities_rad_s=[math.radians(v) for v in raw["joint_velocity_deg_s"]])

    def enable(self, request):
        state = self.get_state({})
        desired = "ENABLED" if request["enabled"] else "DISABLED"
        if state["drive_state"] != desired:
            if request["enabled"]:
                self.arm.enable()
            else:
                self.controller.disable()
        return dict(confirmed=self.get_state({})["drive_state"] == desired)

    def solve_ik(self, request):
        result = self.arm.check_pose({"pose": dict(frame_id=request["frame_id"],
                position_m=request["position_m"], quaternion_xyzw=request["quaternion_xyzw"])})
        return dict(joint_names=self.names, positions_rad=result["joints_rad"])

    def submit(self, kind, request):
        key = request["request_id"].strip()
        if not key:
            raise ValueError("INVALID_ARGUMENT: request_id required")
        fingerprint = hashlib.sha256(json.dumps([kind, request], sort_keys=True, allow_nan=False).encode()).hexdigest()
        with self.lock:
            if key in self.requests:
                entry = self.requests[key]
                if entry["fingerprint"] != fingerprint:
                    raise ValueError("REQUEST_CONFLICT: request_id reused with different parameters")
                status = self.status({"request_id": key, "run_id": ""})
                return {k: v for k, v in dict(accepted=bool(entry["run_id"]), **status).items() if k in ("accepted", "run_id", "state", "outcome")}
            if request.get("expected_instance_id") not in ("", None, self.instance):
                raise ValueError("PROVIDER_RESTART: instance changed")
            if request.get("expected_configuration_revision") not in ("", None, self.info({})["configuration_revision"]):
                raise ValueError("CONFIG_CHANGED: control configuration changed")
            deadline = request["deadline_unix_s"]
            if not math.isfinite(deadline) or not time.time() < deadline <= time.time()+300:
                raise ValueError("INVALID_ARGUMENT: expired or excessive deadline")
            if not self.controller.config["pick_trial"]:
                raise ValueError("DEVICE_NOT_READY: automated motion is disabled")
            speed = self.arm.speed(request)
            if kind == "move_joints":
                names = request["joint_names"]
                values = request["positions_rad"]
                if len(names) != len(set(names)) or set(names) != set(self.names) or len(values) != len(names):
                    raise ValueError("JOINT_SET_MISMATCH")
                mapping = dict(zip(names, values))
                target = [math.degrees(mapping[name]) for name in self.names]
                if not all(math.isfinite(v) for v in target):
                    raise ValueError("INVALID_ARGUMENT: nonfinite joint")
                dispatch = lambda: self.controller.move_joints(target, speed)
            else:
                if request["controlled_frame_id"] != "flange":
                    raise ValueError("FRAME_MISMATCH: controller Tool0 is flange")
                target = self.arm.parse_pose(request)
                path = {"CONTROLLER_PTP": "MovJ", "CARTESIAN_LINEAR": "MovL"}[request["path_type"]]
                dispatch = lambda: self.controller.move_pose(target, path, speed)
            if len(self.requests) >= 10000:
                now = time.time()
                self.requests = {k: row for k, row in self.requests.items()
                                 if row.get("outcome") != "CONFIRMED" or row.get("retain_until", now) >= now}
                if len(self.requests) >= 10000:
                    raise ValueError("REQUEST_CAPACITY: reconcile outstanding operations")
            entry = dict(fingerprint=fingerprint, request_id=key, kind=kind, run_id="", state="FAILED",
                         outcome="INDETERMINATE", deadline=deadline)
            self.requests[key] = entry  # Never replay a request after an ambiguous dispatch.
            self._save()
            if time.time() >= deadline:
                entry.update(state="TIMEOUT", outcome="CONFIRMED", retain_until=time.time()+60)
                self._save()
                raise ValueError("INVALID_ARGUMENT: deadline elapsed before dispatch")
            raw = dispatch()
            entry.update(run_id=raw["run_id"], state=raw["state"])
            self._save()
            return dict(accepted=True, run_id=entry["run_id"], state=entry["state"], outcome="PENDING_RESULT")

    def status(self, request):
        with self.lock:
            return self._status(request)

    def _status(self, request):
        if bool(request.get("run_id")) == bool(request.get("request_id")):
            raise ValueError("INVALID_ARGUMENT: specify exactly one ID")
        entry = self.requests.get(request.get("request_id"))
        if entry is None and request.get("run_id"):
            entry = next((e for e in self.requests.values() if e["run_id"] == request.get("run_id")), None)
        if entry is None or (request.get("family") and request["family"] != entry.get("kind")):
            return dict(known=False, run_id="", request_id=request.get("request_id", ""), state="FAILED", outcome="INDETERMINATE")
        if not entry["run_id"] and entry.get("outcome") != "CONFIRMED":
            return dict(known=True, run_id="", request_id=request.get("request_id", ""), state="FAILED", outcome="INDETERMINATE")
        if entry.get("outcome") == "CONFIRMED":
            return dict(known=True, run_id=entry["run_id"], request_id=entry["request_id"],
                        state=entry["state"], outcome=entry["outcome"])
        raw = self.controller.motion_status(entry["run_id"])
        state = raw["state"]
        outcome = "INDETERMINATE" if state in ("UNKNOWN", "NOT_FOUND") else "PENDING_RESULT" if state in ("PENDING", "RUNNING") else "CONFIRMED"
        if outcome == "CONFIRMED":
            entry.update(state=state, outcome=outcome, retain_until=max(entry.get("deadline", 0), time.time()+60))
            self._save()
        return dict(known=state != "NOT_FOUND", run_id=entry["run_id"], request_id=entry["request_id"],
                    state="FAILED" if state in ("UNKNOWN", "NOT_FOUND") else state, outcome=outcome)

    def stop(self, request):
        result = self.controller.stop()
        measured = self.get_state({})
        idle = measured["motion_state"] == "IDLE"
        return dict(accepted=True, stopped=result["stopped"] and idle,
                    stationary_confirmed=idle, queue_cleared=bool(result["stopped"]))

    def cancel(self, request):
        with self.lock, self.controller._lock:
            state = self.status(request)
            if not state["known"]:
                return dict(accepted=False, stopped=False, state="UNKNOWN")
            if state["outcome"] == "INDETERMINATE":
                return dict(accepted=False, stopped=False, state=state["state"])
            if state["state"] not in ("PENDING", "RUNNING"):
                return dict(accepted=True, stopped=state["outcome"] == "CONFIRMED", state=state["state"])
            current = self.controller.motion_status("")
            if current["run_id"] != state["run_id"]:
                raise ValueError("OWNERSHIP_CONFLICT: refusing to stop another task")
            result = self.stop({})
            return dict(accepted=True, stopped=result["stopped"], state="CANCELED" if result["stopped"] else "RUNNING")


def register(provider, get_controller):
    import arm_pb2 as types
    from google.protobuf.json_format import MessageToDict, ParseDict
    holder = [None, None]
    holder_lock = threading.Lock()
    def adapter():
        controller = get_controller()
        if controller is None:
            raise ValueError("DEVICE_NOT_READY")
        with holder_lock:
            if holder[0] is not controller:
                holder[:] = [controller, StandardArm(controller)]
            return holder[1]

    def register_stream(topic):
        import geometry_msgs_pb2
        import sensor_msgs_pb2

        def stream(request, context):
            while context.is_active():
                sample = adapter().get_state({})
                timestamp = int(sample["sampled_at_unix_s"] * 1e9)
                if topic == "state":
                    yield ParseDict(sample, types.ArmState())
                elif topic == "joint_states" or sample["pose_valid"]:
                    if topic == "joint_states":
                        msg = sensor_msgs_pb2.JointState(name=sample["joint_names"],
                            position=sample["positions_rad"], velocity=sample["velocities_rad_s"])
                    else:
                        msg = geometry_msgs_pb2.PoseStamped()
                        p, q = msg.pose.position, msg.pose.orientation
                        p.x, p.y, p.z = sample["position_m"]
                        q.x, q.y, q.z, q.w = sample["quaternion_xyzw"]
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(timestamp, 10**9)
                    msg.header.frame_id = sample["frame_id"]
                    yield msg
                time.sleep(0.2)

        provider.grpc("robonix/primitive/arm/" + topic)(stream)

    for topic in ("state", "joint_states", "end_pose_stamped"):
        register_stream(topic)

    operations = {"info": "GetArmInfo", "get_state": "GetArmState", "enable": "Enable", "stop": "Stop",
                  "move_pose": "MovePose", "move_joints": "MoveJoints", "solve_ik": "SolveIK"}
    for action in ("move_pose", "move_joints"):
        operations[action+"/status"] = "MotionStatus"
        operations[action+"/cancel"] = "CancelMotion"
    for name, typename in operations.items():
        def make(name, typename):
            response = getattr(types, typename+"_Response")
            def handler(request, context=None):
                try:
                    arm = adapter()
                    data = MessageToDict(request, preserving_proto_field_name=True, always_print_fields_with_no_presence=True)
                    if name in ("move_pose", "move_joints"):
                        result = arm.submit(name, data)
                    elif name == "get_state":
                        result = {"state": arm.get_state(data)}
                    else:
                        if "/" in name:
                            data["family"] = name.split("/")[0]
                        result = getattr(arm, name.split("/")[-1])(data)
                    return ParseDict(dict(ok=True, message="", **result), response())
                except Exception as error:
                    return response(ok=False, message=str(error))
            handler.__name__ = name.replace("/", "_")
            handler.__annotations__ = {"request": getattr(types, typename+"_Request"), "return": response}
            provider.grpc("robonix/primitive/arm/"+name)(handler)
        make(name, typename)
