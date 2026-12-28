# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import hashlib
import os
import pickle
import struct
import threading
import traceback
from pathlib import Path

from ..api.robot import Arm7Aix
from ..errors import PathPlanningError
from ..kinematics.dynamics import URDFDynamics
from ..kinematics.ik import DampedLeastSquaresIK
from ..motion.planner import MotionPlanner
from ..motor.damiao import MotorJointMap


def _read_exact(file_descriptor: int, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        chunk = os.read(file_descriptor, size - len(data))
        if not chunk:
            raise EOFError("Planning control channel is closed")
        data.extend(chunk)
    return bytes(data)


def _read_message(file_descriptor: int) -> dict:
    size = struct.unpack("!Q", _read_exact(file_descriptor, 8))[0]
    return pickle.loads(_read_exact(file_descriptor, size))


def _write_response(path: Path, response: dict) -> None:
    try:
        payload = pickle.dumps(response, protocol=pickle.HIGHEST_PROTOCOL)
    except Exception as exc:
        payload = pickle.dumps(
            {
                "ok": False,
                "error_type": "SerializationError",
                "error_message": f"Unable to return the planning result to the control process: {exc}",
            },
            protocol=pickle.HIGHEST_PROTOCOL,
        )
    temporary_path = path.with_suffix(path.suffix + ".tmp")
    with temporary_path.open("wb") as stream:
        stream.write(payload)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary_path, path)


def _response_for_exception(error: Exception) -> dict:
    return {
        "ok": False,
        "error_type": type(error).__name__,
        "error_message": str(error),
        "traceback": traceback.format_exc(),
    }


def _release_cancel_callbacks(value, seen=None) -> None:
    """Strip cancellation callbacks from the planning result because they cannot cross process boundaries."""
    if value is None or isinstance(value, (str, bytes, int, float, bool)):
        return
    if seen is None:
        seen = set()
    identity = id(value)
    if identity in seen:
        return
    seen.add(identity)

    if isinstance(value, dict):
        for item in value.values():
            _release_cancel_callbacks(item, seen)
        return
    if isinstance(value, (tuple, list, set)):
        for item in value:
            _release_cancel_callbacks(item, seen)
        return

    if hasattr(value, "_cancel_check"):
        value._cancel_check = None
    for attribute in ("sampler", "_samples", "_segments"):
        if hasattr(value, attribute):
            _release_cancel_callbacks(getattr(value, attribute), seen)


class _PlanningContext:
    """Reuse the kinematic model, IK solver, and planner in the persistent planning process."""

    def __init__(self, config: dict, root: str, config_version: int):
        self.robot = Arm7Aix.__new__(Arm7Aix)
        self.robot._root = Path(root)
        self.robot._config = config
        self.config_version = -1
        self.kinematic_signature = None
        self.ik_signature = None
        self.dynamics_signature = None
        self.refresh(config, root, config_version)

    def _kinematic_signature_for(self, config: dict, root: str) -> tuple:
        kinematics = config["kinematics"]
        urdf_path = Path(kinematics["urdf"])
        if not urdf_path.is_absolute():
            urdf_path = Path(root) / urdf_path
        urdf_path = urdf_path.resolve()
        stat = urdf_path.stat()
        tool_offset = kinematics["tool_offset"]
        return (
            str(urdf_path),
            stat.st_size,
            stat.st_mtime_ns,
            hashlib.sha256(urdf_path.read_bytes()).digest(),
            kinematics["base_link"],
            kinematics["tool_link"],
            tuple(kinematics["joint_names"]),
            tuple(tool_offset["xyz"]),
            tuple(tool_offset["rpy"]),
        )

    @staticmethod
    def _ik_signature_for(config: dict) -> tuple:
        limits = tuple(
            (
                name,
                float(motor["limits"]["q_min"]),
                float(motor["limits"]["q_max"]),
            )
            for name, motor in config["motors"].items()
        )
        return limits, pickle.dumps(config["kinematics"]["ik"], protocol=5)

    @staticmethod
    def _dynamics_signature_for(config: dict) -> bytes:
        return pickle.dumps(
            (config["dynamics"], config["installation"]["base_rpy"]),
            protocol=5,
        )

    def refresh(self, config: dict, root: str, config_version: int) -> None:
        model_signature = self._kinematic_signature_for(config, root)
        dynamics_signature = self._dynamics_signature_for(config)
        if model_signature != self.kinematic_signature:
            self.robot._root = Path(root)
            self.robot._config = config
            self.robot._configure_model(config)
            self.kinematic_signature = model_signature
            self.ik_signature = self._ik_signature_for(config)
            self.dynamics_signature = dynamics_signature
        else:
            self.robot._root = Path(root)
            self.robot._config = config
            ik_signature = self._ik_signature_for(config)
            if ik_signature != self.ik_signature:
                limits = [
                    (motor["limits"]["q_min"], motor["limits"]["q_max"])
                    for motor in config["motors"].values()
                ]
                self.robot._ik = DampedLeastSquaresIK(
                    self.robot._kinematics,
                    limits,
                    config["kinematics"]["ik"],
                )
                self.ik_signature = ik_signature
            self.robot._planner = MotionPlanner(
                self.robot._kinematics,
                self.robot._ik,
                config,
            )
            self.robot._motor_maps = tuple(
                MotorJointMap.from_config(name, item)
                for name, item in config["motors"].items()
            )
            if dynamics_signature != self.dynamics_signature:
                self.robot._dynamics = URDFDynamics(
                    self.robot._kinematics,
                    config["dynamics"],
                    config["installation"]["base_rpy"],
                )
                self.dynamics_signature = dynamics_signature
        self.config_version = int(config_version)

    def run(self, message: dict, cancel_event: threading.Event):
        request = message["request"]
        requested_version = int(message["config_version"])
        if requested_version != self.config_version:
            raise RuntimeError(
                "planning worker configuration version mismatch: "
                f"worker={self.config_version}, request={requested_version}"
            )
        self.robot._planner.set_cancel_event(cancel_event)
        operation = request["operation"]
        try:
            if operation == "planner_method":
                method = getattr(self.robot._planner, request["method"])
                result = method(*request["args"], **request["kwargs"])
            elif operation in {"compile_cartesian_program", "compile_motion_program"}:
                planned = self.robot._compile_motion_program(
                    *request["args"], **request["kwargs"]
                )
                if cancel_event.is_set():
                    raise PathPlanningError("motion planning cancelled")
                repeat_result = self.robot._prepare_repeating_motion_program(planned)
                result = {"planned": planned, "repeat_result": repeat_result}
            else:
                raise ValueError(f"Unsupported planning task type: {operation}")

            if cancel_event.is_set():
                raise PathPlanningError("motion planning cancelled")
            _release_cancel_callbacks(result)
            return result
        finally:
            self.robot._planner.set_cancel_event(None)


def main() -> int:
    input_fd = os.sys.stdin.fileno()
    context = None
    current_task_id = None
    cancel_event = None
    plan_thread = None
    try:
        while True:
            try:
                message = _read_message(input_fd)
            except EOFError:
                if cancel_event is not None:
                    cancel_event.set()
                if plan_thread is not None:
                    plan_thread.join(timeout=5.0)
                return 0

            kind = message.get("kind")
            if kind == "initialize":
                try:
                    context = _PlanningContext(
                        message["config"],
                        message["root"],
                        message["config_version"],
                    )
                    response = {"ok": True, "result": {"ready": True}}
                except Exception as exc:
                    response = _response_for_exception(exc)
                _write_response(Path(message["response_path"]), response)
                if not response["ok"]:
                    return 1
                continue

            if kind == "update_config":
                try:
                    if context is None:
                        raise RuntimeError("planning worker is not initialized")
                    if plan_thread is not None:
                        plan_thread.join()
                    context.refresh(
                        message["config"],
                        message["root"],
                        message["config_version"],
                    )
                    response = {"ok": True, "result": {"ready": True}}
                except Exception as exc:
                    response = _response_for_exception(exc)
                _write_response(Path(message["response_path"]), response)
                continue

            if kind == "plan":
                if context is None:
                    response = {
                        "ok": False,
                        "error_type": "StateError",
                        "error_message": "Planning process is not initialized",
                    }
                    _write_response(Path(message["response_path"]), response)
                    continue
                if plan_thread is not None and plan_thread.is_alive():
                    response = {
                        "ok": False,
                        "error_type": "StateError",
                        "error_message": "Planning process is still handling the previous task",
                    }
                    _write_response(Path(message["response_path"]), response)
                    continue
                if plan_thread is not None:
                    plan_thread.join()
                current_task_id = message["task_id"]
                cancel_event = threading.Event()
                plan_thread = threading.Thread(
                    target=_run_plan,
                    args=(context, message, cancel_event),
                    name="arm7aix-planning-job",
                    daemon=True,
                )
                plan_thread.start()
                continue

            if kind == "cancel":
                if message.get("task_id") == current_task_id and cancel_event is not None:
                    cancel_event.set()
                continue

            if kind == "shutdown":
                if cancel_event is not None:
                    cancel_event.set()
                if plan_thread is not None:
                    plan_thread.join(timeout=5.0)
                _write_response(
                    Path(message["response_path"]),
                    {"ok": True, "result": {"stopped": True}},
                )
                return 0
    except Exception:
        traceback.print_exc()
        return 2


def _run_plan(context, message, cancel_event):
    try:
        result = context.run(message, cancel_event)
        response = {"ok": True, "result": result}
    except Exception as exc:
        response = _response_for_exception(exc)
    try:
        _write_response(Path(message["response_path"]), response)
    except OSError:
        traceback.print_exc()


if __name__ == "__main__":
    raise SystemExit(main())
