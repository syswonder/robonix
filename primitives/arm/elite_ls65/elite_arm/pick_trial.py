# SPDX-License-Identifier: Apache-2.0
"""Pick manipulation MCP (native_pose) for robonix_pick_pilot."""

from __future__ import annotations

import json
import logging
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable
from uuid import uuid4

from .kinematics import pick_pose_to_tcp, rotvec_to_quaternion, vector

import pick_pilot_mcp

log = logging.getLogger("elite_arm.pick_trial")

_STATIONARY_VEL = 0.025
_STATUS_OPEN = {"PENDING", "RUNNING"}


def _ok_response(result: dict):
    import pick_pilot_mcp  # noqa: PLC0415

    return pick_pilot_mcp.Empty_Response(
        ok=True,
        message="",
        result_json=json.dumps(result, ensure_ascii=False, allow_nan=False),
    )


def _ok_exchange(result: dict):
    import pick_pilot_mcp  # noqa: PLC0415

    return pick_pilot_mcp.Exchange_Response(
        ok=True,
        message="",
        result_json=json.dumps(result, ensure_ascii=False, allow_nan=False),
    )


def _fail_exchange(message: str):
    import pick_pilot_mcp  # noqa: PLC0415

    return pick_pilot_mcp.Exchange_Response(ok=False, message=message, result_json="{}")


def _fail_empty(message: str):
    import pick_pilot_mcp  # noqa: PLC0415

    return pick_pilot_mcp.Empty_Response(ok=False, message=message, result_json="{}")


def _load_json(req) -> dict:
    raw = getattr(req, "request_json", "") or ""
    if not raw.strip():
        return {}
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError("request_json must be a JSON object")
    return data


def tcp_to_pick_pose(frame_id: str, tcp: tuple[float, ...]) -> dict:
    qx, qy, qz, qw = rotvec_to_quaternion(tcp[3], tcp[4], tcp[5])
    return {
        "frame_id": frame_id,
        "position_m": [tcp[0], tcp[1], tcp[2]],
        "quaternion_xyzw": [qx, qy, qz, qw],
    }


@dataclass
class MotionJob:
    run_id: str
    kind: str
    state: str = "PENDING"
    message: str = ""
    cancel: threading.Event = field(default_factory=threading.Event)
    thread: threading.Thread | None = None


class PickTrialRuntime:
    def __init__(self, settings_ref: Callable[[], Any], arm_ref: Callable[[], Any]):
        self._settings_ref = settings_ref
        self._arm_ref = arm_ref
        self._lock = threading.RLock()
        self._jobs: dict[str, MotionJob] = {}

    @property
    def settings(self):
        settings = self._settings_ref()
        if settings is None:
            raise RuntimeError("arm settings not initialized")
        return settings

    def _arm(self):
        arm = self._arm_ref()
        if arm is None or not arm.active:
            raise RuntimeError("arm is not active")
        return arm

    def _move_time(self, speed_scale: float) -> float:
        bounded = max(0.01, min(1.0, float(speed_scale)))
        return max(0.5, self.settings.move_time_s / bounded)

    def _stationary(self, velocities: tuple[float, ...]) -> bool:
        return max(abs(v) for v in velocities) <= _STATIONARY_VEL

    def _read_state(self) -> dict:
        s = self.settings
        arm = self._arm()
        sample = arm.refresh()
        with self._lock:
            moving = any(job.state in _STATUS_OPEN for job in self._jobs.values())
        stationary = self._stationary(sample.velocities) and not moving
        enabled = bool(s.motion_enabled and arm.active)
        faults: list[str] = []
        if not s.motion_enabled:
            faults.append("motion_disabled")
        return {
            "enabled": enabled,
            "ready": enabled and stationary,
            "faults": faults,
            "stationary": stationary,
            "pose": tcp_to_pick_pose(s.base_frame, sample.tcp),
            "joints_rad": list(sample.positions),
        }

    def capabilities(self) -> dict:
        s = self.settings
        trial = bool(s.pick_trial and s.motion_enabled)
        return {
            "frame_id": s.base_frame,
            "native_pose_move": trial,
            "native_linear_move": trial,
            "stop": trial,
        }

    def check_pose(self, payload: dict) -> dict:
        pose = payload.get("pose")
        if not isinstance(pose, dict):
            raise ValueError("pose required")
        if pose.get("frame_id") != self.settings.base_frame:
            raise ValueError(f"pose frame must be {self.settings.base_frame}")
        tcp = pick_pose_to_tcp(pose)
        lo, hi = self.settings.workspace_min, self.settings.workspace_max
        if any(tcp[i] < lo[i] or tcp[i] > hi[i] for i in range(3)):
            raise ValueError(f"TCP position outside workspace: {tcp[:3]}")
        return {"check_level": "endpoint_only"}

    def _launch(self, kind: str, worker) -> dict:
        if not self.settings.pick_trial:
            raise RuntimeError("pick_trial is disabled for this arm instance")
        if not self.settings.motion_enabled:
            raise RuntimeError("motion_enabled is false")
        run_id = uuid4().hex
        job = MotionJob(run_id=run_id, kind=kind)

        def run():
            job.state = "RUNNING"
            try:
                worker(job)
                if job.cancel.is_set():
                    job.state = "CANCELED"
                    job.message = "canceled"
                elif job.state == "RUNNING":
                    job.state = "SUCCEEDED"
            except Exception as exc:
                log.error("motion %s failed: %s", run_id, exc)
                job.state = "FAILED"
                job.message = str(exc)

        job.thread = threading.Thread(target=run, name=f"pick-{kind}-{run_id[:8]}", daemon=True)
        with self._lock:
            if any(existing.state in _STATUS_OPEN for existing in self._jobs.values()):
                raise RuntimeError("arm motion is already in progress")
            while len(self._jobs) >= 64:
                del self._jobs[next(iter(self._jobs))]
            self._jobs[run_id] = job
        job.thread.start()
        return {"run_id": run_id, "state": "PENDING"}

    def _wait_settle(self, job: MotionJob, move_time: float) -> None:
        arm = self._arm()
        deadline = time.monotonic() + move_time + 8.0
        while time.monotonic() < deadline:
            if job.cancel.is_set():
                return
            sample = arm.refresh()
            if self._stationary(sample.velocities):
                return
            time.sleep(0.05)
        raise TimeoutError("arm did not become stationary")

    def native_move_pose(self, payload: dict) -> dict:
        path = payload.get("path", "linear")
        if path not in ("free", "linear"):
            raise ValueError("path must be free or linear")
        speed_scale = float(payload.get("speed_scale", 0.1))
        self.check_pose({"pose": payload["pose"]})
        tcp = pick_pose_to_tcp(payload["pose"])
        move_time = self._move_time(speed_scale)
        linear = path == "linear"
        preserve_live_orientation = bool(payload.get("preserve_live_orientation"))

        def worker(job: MotionJob) -> None:
            if job.cancel.is_set():
                return
            target_tcp = list(tcp)
            if preserve_live_orientation:


                target_tcp[3:6] = self._arm().refresh().tcp[3:6]
            log.info(
                "Primary target TCP xyz_mm=(%.2f, %.2f, %.2f) rvec=(%.6f, %.6f, %.6f) preserve_live_orientation=%s",
                target_tcp[0] * 1000,
                target_tcp[1] * 1000,
                target_tcp[2] * 1000,
                target_tcp[3],
                target_tcp[4],
                target_tcp[5],
                preserve_live_orientation,
            )
            self._arm().command_pose_via_tcp(target_tcp, move_time, linear=linear)
            self._wait_settle(job, move_time)

        return self._launch("native_move_pose", worker)

    def native_move_joints(self, payload: dict) -> dict:
        joints = vector(payload.get("joints_rad"), 6, "joints_rad")
        speed_scale = float(payload.get("speed_scale", 0.1))
        move_time = self._move_time(speed_scale)
        names = list(self.settings.joint_names)

        def worker(job: MotionJob) -> None:
            if job.cancel.is_set():
                return
            self._arm().command_joints(
                names, list(joints), time.time(), move_time_s=move_time
            )
            self._wait_settle(job, move_time)

        return self._launch("native_move_joints", worker)

    def motion_status(self, payload: dict) -> dict:
        key = str(payload.get("operation_id", ""))
        with self._lock:
            job = self._jobs.get(key)
        if job is None:
            return {"state": "NOT_FOUND", "message": "unknown operation_id"}
        return {"state": job.state, "message": job.message}

    def stop_motion(self) -> dict:
        with self._lock:
            for job in self._jobs.values():
                if job.state in _STATUS_OPEN:
                    job.cancel.set()
        try:
            self._arm().halt_motion()
        except Exception as exc:
            log.warning("stop_motion halt: %s", exc)
        sample = self._arm().refresh()
        return {"stopped": self._stationary(sample.velocities)}


def register(provider, settings_ref: Callable[[], Any], arm_ref: Callable[[], Any]) -> PickTrialRuntime:
    runtime = PickTrialRuntime(settings_ref, arm_ref)

    @provider.mcp("robonix/primitive/elite_ls65/state")
    def state(_req: pick_pilot_mcp.Empty_Request) -> pick_pilot_mcp.Empty_Response:
        try:
            return _ok_response(runtime._read_state())
        except Exception as exc:
            return _fail_empty(str(exc))

    @provider.mcp("robonix/primitive/elite_ls65/arm_capabilities")
    def arm_capabilities(_req: pick_pilot_mcp.Empty_Request) -> pick_pilot_mcp.Empty_Response:
        return _ok_response(runtime.capabilities())

    @provider.mcp("robonix/primitive/elite_ls65/check_pose")
    def check_pose(req: pick_pilot_mcp.Exchange_Request) -> pick_pilot_mcp.Exchange_Response:
        try:
            return _ok_exchange(runtime.check_pose(_load_json(req)))
        except Exception as exc:
            return _fail_exchange(str(exc))

    @provider.mcp("robonix/primitive/elite_ls65/native_move_pose")
    def native_move_pose(req: pick_pilot_mcp.Exchange_Request) -> pick_pilot_mcp.Exchange_Response:
        try:
            return _ok_exchange(runtime.native_move_pose(_load_json(req)))
        except Exception as exc:
            return _fail_exchange(str(exc))

    @provider.mcp("robonix/primitive/elite_ls65/native_move_joints")
    def native_move_joints(req: pick_pilot_mcp.Exchange_Request) -> pick_pilot_mcp.Exchange_Response:
        try:
            return _ok_exchange(runtime.native_move_joints(_load_json(req)))
        except Exception as exc:
            return _fail_exchange(str(exc))

    @provider.mcp("robonix/primitive/elite_ls65/native_motion_status")
    def native_motion_status(req: pick_pilot_mcp.Exchange_Request) -> pick_pilot_mcp.Exchange_Response:
        try:
            return _ok_exchange(runtime.motion_status(_load_json(req)))
        except Exception as exc:
            return _fail_exchange(str(exc))

    @provider.mcp("robonix/primitive/elite_ls65/stop_motion")
    def stop_motion(_req: pick_pilot_mcp.Empty_Request) -> pick_pilot_mcp.Empty_Response:
        try:
            return _ok_response(runtime.stop_motion())
        except Exception as exc:
            return _fail_empty(str(exc))

    return runtime
