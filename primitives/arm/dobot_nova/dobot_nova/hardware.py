# SPDX-License-Identifier: MulanPSL-2.0
"""Dobot Nova arm lifecycle, observed state and bounded Cartesian motion."""
from contextlib import contextmanager
import threading
import time
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from handeye.capture import motion_idle
from handeye.geometry import pose_to_transform, target_flange, transform_to_pose
from handeye.robot import DobotRobot, MotionRejected, RobotError, _numbers, _pose, _reply
from handeye.workflow import check_motion_endpoints

from .config import Installation
from .guard import Busy, Guard, Unavailable


class Cancelled(RuntimeError):
    pass


def error_detail(error):
    if isinstance(error, OSError):
        return f"{type(error).__name__} while accessing the installation or controller"
    return str(error) or type(error).__name__


def tcp_message_values(flange_pose, offset):
    """Return metre XYZ and xyzw quaternion for the measured TCP."""
    transform = pose_to_transform(flange_pose) @ offset
    return transform[:3, 3] / 1000, Rotation.from_matrix(transform[:3, :3]).as_quat()


def flange_from_tcp(position, quaternion, offset):
    """Reject malformed external geometry before controller access."""
    xyz = np.asarray(position, dtype=float)
    xyzw = np.asarray(quaternion, dtype=float)
    if (xyz.shape != (3,) or xyzw.shape != (4,)
            or not np.all(np.isfinite(xyz)) or not np.all(np.isfinite(xyzw))):
        raise ValueError("Pose must contain finite metre XYZ and an xyzw quaternion")
    if not np.isclose(np.linalg.norm(xyzw), 1.0, atol=1e-6, rtol=0):
        raise ValueError("Pose orientation must be a unit quaternion")
    target = np.eye(4)
    target[:3, 3] = xyz * 1000
    target[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    return target_flange(target, offset)


class Hardware:
    def __init__(self):
        self._state_lock = threading.RLock()
        self._operation = threading.Lock()
        self._cancel = None
        self._stop = threading.Event()
        self._stop.set()
        self._robot = self._guard = self._installation = None
        self._active = False
        self._fault = ""
        self._session = ""
        self._cleanup = None
        self._cleanup_error = ""
        self._generation = 0

    @contextmanager
    def _exclusive(self):
        if not self._operation.acquire(blocking=False):
            raise Busy("Another arm operation is in progress")
        try:
            with self._state_lock:
                if self._cleanup is not None and self._cleanup.is_alive():
                    raise Busy("Cleanup is still running")
                if self._fault:
                    raise Unavailable("Inspect the installation and restart after a fault")
                generation = self._generation
            yield generation
        finally:
            self._operation.release()

    def initialize(self, settings):
        with self._exclusive():
            if self._guard is not None:
                raise Unavailable("Close the arm before changing configuration")
            self._installation = None
            self._installation = Installation(settings)

    def activate(self):
        with self._exclusive() as generation:
            if self._active:
                return
            if self._installation is None or self._guard is not None:
                raise Unavailable("Arm is unconfigured or still closing")
            self._guard = Guard(self._installation.directory,
                                require_task_owner=self._installation.require_task_owner)
            try:
                with self._guard.operation():
                    self._open(generation)
            except BaseException:
                # Concurrent deactivation needs the live adapter to verify rest.
                with self._state_lock:
                    closing = generation != self._generation
                if not closing:
                    self._close_devices()
                raise

    def _open(self, generation):
        self._robot = DobotRobot(self._installation.config["robot"],
                                 tcp_offset=self._installation.offset,
                                 feedback_only=not self._installation.motion_enabled)
        self._robot.capture_feedback()
        with self._state_lock:
            if generation != self._generation:
                raise Unavailable("Activation canceled by deactivation")
            if not self._installation.require_task_owner and self._guard.pending():
                self._fault = "Unresolved operation requires physical review"
            self._session = uuid.uuid4().hex
            self._guard.publish_session(self._session, self._installation.digest)
            self._active = True
            self._stop.clear()

    def session(self):
        with self._state_lock:
            self._require_active()
            return self._session

    def _require_active(self, session=None):
        if not self._active or self._robot is None:
            raise Unavailable("Arm is not active")
        if session is not None and session != self._session:
            raise Unavailable("Arm session changed. Open a new stream")
        return self._robot

    @staticmethod
    def _check_cancel(context, cancel):
        if cancel.is_set() or (context is not None and not context.is_active()):
            raise Cancelled("Request canceled")

    def move_tcp(self, position, quaternion, context=None, *, session=None):
        with self._exclusive():
            with self._state_lock:
                robot = self._require_active(session)
                if not self._installation.motion_enabled:
                    raise Unavailable("Arm motion is disabled")
                # A late callback must never cancel a subsequent request.
                cancel = threading.Event()
                self._cancel = cancel
            try:
                if context is not None and context.add_callback(cancel.set) is False:
                    raise Cancelled("Request closed before dispatch")
                self._check_cancel(context, cancel)
                with self._guard.operation():
                    if self._guard.pending():
                        raise Unavailable("Unresolved operation requires physical review")
                    self._check_command(context)
                    self._move(robot, position, quaternion, context, cancel)
            finally:
                with self._state_lock:
                    self._cancel = None

    def _check_command(self, context):
        self._installation.check_installation()
        self._guard.check_command(context, self._installation.require_task_owner,
                                  self.session(), self._installation.digest)

    def _move(self, robot, position, quaternion, context, cancel):
        installation = self._installation
        target = flange_from_tcp(position, quaternion, installation.offset)
        check_motion_endpoints(installation.config, target=target)
        pose = transform_to_pose(target)
        current = pose_to_transform(robot.capture_feedback()[-1]["flange_pose_mm_deg"])
        check_motion_endpoints(installation.config, current=current, target=target)
        joints = robot.read_joints()
        installation.check_joints(joints)
        raw = robot._sdk.robot_control.InverseKin(
            pose, use_joint_near=1, joint_near=joints, user=0, tool=0)
        installation.check_joints(_numbers(_reply(raw, "InverseKin"), 6, "InverseKin"))
        installation.check_installation()
        self._check_cancel(context, cancel)
        dispatched = False
        stop_acknowledged = False

        def before_submit():
            self._check_command(context)
            start = pose_to_transform(robot.capture_feedback()[-1]["flange_pose_mm_deg"])
            check_motion_endpoints(installation.config, current=start, target=target)
            travel_s = np.linalg.norm(target[:3, 3] - start[:3, 3]) / installation.speed_mm_s
            if travel_s >= installation.move_timeout_s:
                raise ValueError("Flange travel at the configured speed cannot fit the motion timeout")
            self._check_cancel(context, cancel)

        def on_dispatch():
            nonlocal dispatched
            dispatched = True

        def on_stop_acknowledged():
            nonlocal stop_acknowledged
            stop_acknowledged = True

        self._guard.mark_pending()
        try:
            robot.move_flange(pose, installation.speed_mm_s, timeout_s=installation.move_timeout_s,
                              cancel_event=cancel, before_submit=before_submit,
                              on_dispatch=on_dispatch, on_stop_acknowledged=on_stop_acknowledged)
            self._guard.complete()
        except BaseException as error:
            if not dispatched or isinstance(error, MotionRejected):
                self._guard.complete()
                raise
            recoverable = (stop_acknowledged and not cancel.is_set()
                           and isinstance(error, (RobotError, ValueError, OSError)))
            try:
                self._confirm_stopped(acknowledged=recoverable)
                if recoverable:
                    self._guard.complete()
            except Exception as stop_error:
                self._record_stop_failure(stop_error)
                recoverable = False
            if not recoverable:
                with self._state_lock:
                    self._fault = (error_detail(error) + " " + self._cleanup_error).strip()
            raise

    def status(self, after_sequence=-1, session_id=""):
        if type(after_sequence) is not int or after_sequence < -1:
            raise ValueError("after_sequence must be -1 or a nonnegative integer")
        with self._state_lock:
            robot = self._require_active()
            if (after_sequence >= 0 or session_id) and session_id != self._session:
                raise ValueError("Feedback session changed. Restart the observation window")
            samples = robot.capture_feedback(None if after_sequence == -1 else after_sequence)
            return {"session_id": self._session, "arm_samples": samples,
                    "busy": self._operation.locked(), "fault": self._fault}

    def joint_sample(self, session=None):
        with self._state_lock:
            packet, received_at = self._require_active(session)._snapshot()
            self._robot._verify_frames(packet, feedback_only=True)
            positions = _pose(packet.joint_state.q_actual, "actual feedback joints")
            velocities = _pose(packet.joint_state.qd_actual, "actual feedback joint speeds")
            return np.deg2rad(positions), np.deg2rad(velocities), received_at

    def tcp_sample(self, session=None):
        with self._state_lock:
            record = self._require_active(session).capture_feedback()[-1]
            return tcp_message_values(record["flange_pose_mm_deg"], self._installation.offset)

    def wait(self, seconds):
        return self._stop.wait(seconds)

    def _close_devices(self):
        if self._robot is not None:
            self._robot.close()
            self._robot = None
        if self._guard is not None:
            self._guard.close()
            self._guard = None

    def _confirm_stopped(self, *, acknowledged=False):
        # A late command after cancellation or a lost reply is still unresolved.
        command = None if acknowledged else self._robot._snapshot()[0].current_command_id
        started = time.monotonic()
        deadline = started + 5
        while time.monotonic() < deadline:
            time.sleep(.02)
            sample = self._robot.capture_feedback()[-1]
            state = sample["state"]
            if state["error"]:
                raise Unavailable("Controller fault during stop confirmation")
            if sample["received_at"] > started and motion_idle(state):
                current = self._robot.status()
                if command is not None and current["current_command_id"] != command:
                    raise Unavailable("Command changed during stop confirmation")
                if motion_idle(current) and time.monotonic() < deadline:
                    return
        raise Unavailable("Controller did not confirm a stationary arm after Stop")

    def _record_stop_failure(self, error):
        self._cleanup_error = f"Stop verification failed: {error_detail(error)}"
        try:
            self._guard.mark_pending(stop_failed=True)
        except Exception as marker_error:
            self._cleanup_error += f" (cannot record fault: {error_detail(marker_error)})"

    def _cleanup_worker(self):
        # The caller has a deadline. Keep ownership if the SDK returns later.
        with self._operation:
            try:
                if self._robot is not None and self._installation.motion_enabled:
                    with self._guard.operation():
                        self._confirm_stopped()
            except Exception as error:
                self._record_stop_failure(error)
            try:
                self._close_devices()
            except Exception as error:
                self._cleanup_error += f" Arm close failed: {error_detail(error)}"

    def deactivate(self, timeout_s=14):
        with self._state_lock:
            self._generation += 1
            self._active = False
            self._stop.set()
            if self._cancel is not None:
                self._cancel.set()
            if self._cleanup is None or not self._cleanup.is_alive():
                if self._cleanup_error and self._guard is None:
                    raise Unavailable(self._cleanup_error)
                self._cleanup = threading.Thread(target=self._cleanup_worker,
                                                 name="dobot-cleanup", daemon=True)
                self._cleanup.start()
            worker = self._cleanup
        worker.join(timeout=timeout_s)
        with self._state_lock:
            if worker.is_alive() or self._cleanup_error:
                self._fault = self._cleanup_error or "Arm cleanup exceeded its deadline"
                raise Unavailable(self._fault)
