# SPDX-License-Identifier: MulanPSL-2.0
"""Bind each capability to its configured instance on the same host."""
from contextlib import ExitStack
import json
import os
import time

import dh_pgi_pb2
import robonix_contracts_pb2_grpc as contracts
from handeye.workflow import setup_signature
from pgi_hand.motion import PGISettings
from robonix_device_guard import Busy, trusted_json
from nova5_wrist.calibration import load_calibration
from nova5_wrist.feedback import ArmFeedback, binding

from .runtime import await_call, check_cancel

ARM_STATUS = "robonix/primitive/arm/dobot_nova/status"
PGI_STATUS = "robonix/primitive/gripper/dh_pgi/status"
PGI_PREPARE = "robonix/primitive/gripper/dh_pgi/prepare"
STUBS = {
    ARM_STATUS: contracts.RobonixPrimitiveArmDobotNovaStatusStub,
    PGI_STATUS: contracts.RobonixPrimitiveGripperDhPgiStatusStub,
    PGI_PREPARE: contracts.RobonixPrimitiveGripperDhPgiPrepareStub,
    "robonix/primitive/arm/pos_command": contracts.RobonixPrimitiveArmPosCommandStub,
    "robonix/primitive/gripper/info": contracts.RobonixPrimitiveGripperInfoStub,
    "robonix/primitive/gripper/move": contracts.RobonixPrimitiveGripperMoveStub,
    "robonix/primitive/camera/snapshot": contracts.RobonixPrimitiveCameraSnapshotStub,
}


class HardwareClient(ExitStack):
    """Pin both activations and attach the journal owner to every write."""

    def __init__(self, settings_file, settings, task_id, guard, *, vision=True):
        super().__init__()
        self.settings_file = settings_file
        current, self.settings_hash = trusted_json(settings_file)
        if current != settings:
            raise RuntimeError("Settings changed while starting the action")
        self.settings = settings
        self.path = settings_file.parent / settings["calibration_config"]
        self.calibration = load_calibration(self.path, vision=vision)
        self.pgi = PGISettings.from_config(self.calibration[0])
        self.guard = guard
        self.task_id = task_id
        self.consumer = os.environ.get("RBNX_INSTANCE_NAME", "nova5_pick_return")
        self.arm = settings.get("arm_provider_id", "nova5_arm")
        self.gripper = settings.get("gripper_provider_id", "nova5_gripper")
        self.camera = settings.get("camera_provider_id", "nova5_wrist_rgb")
        providers = (self.arm, self.gripper, self.camera) if vision else (self.arm, self.gripper)
        if any(not isinstance(name, str) or not name.strip() for name in providers):
            raise ValueError("Specify provider names for this action")
        self.stubs = {}
        self.feedback = None
        self.session_id = ""
        self.gripper_session = ""
        self.last_stamp = 0
        self.view_deadline = None

    @property
    def metadata(self):
        if not self.session_id or not self.gripper_session:
            raise RuntimeError("Missing hardware sessions before dispatch")
        return (("x-robonix-task-id", self.task_id),
                ("x-robonix-arm-session", self.session_id),
                ("x-robonix-gripper-session", self.gripper_session),
                ("x-robonix-config-sha256", self.calibration[-1][0]))

    def check_view(self):
        if self.view_deadline is not None and time.monotonic() >= self.view_deadline:
            raise ValueError("Wrist observation expired")

    def check_installation(self):
        self.guard.check_task(self.task_id)
        try:
            config, intrinsic, _, _ = self.calibration
            # Recheck file identities without repeating geometry validation.
            config_hash = trusted_json(self.path)[1]
            if intrinsic is None:
                signature = config_hash, trusted_json(self.path.parent / config["files"]["plane"])[1]
            else:
                signature = config_hash, setup_signature(config)
        except (OSError, ValueError) as error:
            raise RuntimeError("Calibration changed during the action") from error
        if trusted_json(self.settings_file)[1] != self.settings_hash or signature != self.calibration[-1]:
            raise RuntimeError("Settings or calibration changed during the action")

    def before_command(self):
        self.check_installation()
        self.check_view()

    def connect(self, contract):
        if contract not in self.stubs:
            if contract.startswith("robonix/primitive/arm/"):
                provider = self.arm
            elif contract == "robonix/primitive/camera/snapshot":
                provider = self.camera
            else:
                provider = self.gripper
            stub = STUBS[contract]
            channel = self.enter_context(binding(provider, contract, self.consumer))
            self.stubs[contract] = stub(channel)
        return self.stubs[contract]

    def capture_feedback(self, after_sequence=None, *, for_stop=False):
        if self.feedback is None:
            self.feedback = ArmFeedback(self.connect(ARM_STATUS), include_joints=True)
        rows = self.feedback.capture_feedback(after_sequence, for_stop=for_stop)
        self.session_id = self.feedback.session_id
        return rows

    def wait_idle(self, deadline, cancel=None):
        # The PGI acknowledges a write before its observer releases operation.lock.
        while time.monotonic() < deadline:
            try:
                self.guard.check_task(self.task_id)
                return
            except Busy:
                if cancel is not None and cancel.is_set():
                    break
                time.sleep(.02)
        raise RuntimeError("Device operation still in progress or interrupted")

    def _pgi_reading(self):
        response = self.connect(PGI_STATUS).GetStatus(
            dh_pgi_pb2.GetStatus_Request(session_id=self.gripper_session), timeout=6
        )
        if not response.session_id or (self.gripper_session and response.session_id != self.gripper_session):
            raise RuntimeError("PGI session changed")
        if not response.HasField("hand"):
            raise RuntimeError("Missing PGI feedback")
        stamp = response.stamp.sec * 1_000_000_000 + response.stamp.nanosec
        if (not 0 <= response.stamp.nanosec < 1_000_000_000 or stamp <= self.last_stamp
                or not 0 <= time.time_ns() - stamp <= 4_000_000_000):
            raise RuntimeError("Stale or repeated PGI feedback")
        self.gripper_session = response.session_id
        self.last_stamp = stamp
        hand = response.hand
        print("hand_feedback", json.dumps({
            "stamp_ns": stamp, "target_position_raw": hand.target_position_raw,
            "position_raw": hand.position_raw, "grip_status_raw": hand.grip_status_raw,
            "initialization_raw": hand.initialization_raw, "io_mode_raw": hand.io_mode_raw,
            "force_setpoint_percent": hand.force_setpoint_percent,
            "speed_setpoint_percent": hand.speed_setpoint_percent, "fault": response.fault,
        }), flush=True)
        return response

    def prepare_hand(self, cancel):
        # The first status can report the missing initialization or setpoints
        # that Prepare corrects. The provider checks latched faults under its lock.
        response = self._pgi_reading()
        row = response.hand
        if (response.fault and row.initialization_raw == 1
                and row.force_setpoint_percent == self.pgi.force_setpoint_percent
                and row.speed_setpoint_percent == self.pgi.speed_setpoint_percent):
            raise RuntimeError(f"PGI status: {response.fault}")
        if (row.initialization_raw not in (0, 1) or row.grip_status_raw != 1 or row.io_mode_raw != 0
                or not 0 <= row.position_raw == row.target_position_raw <= 1000):
            raise RuntimeError(f"PGI not empty and ready for preparation: {response.fault or row}")
        stub = self.connect(PGI_PREPARE)
        self.before_command()
        check_cancel(cancel)
        request = dh_pgi_pb2.Prepare_Request(session_id=self.gripper_session)
        result = await_call(stub.Prepare.future(request, timeout=10, metadata=self.metadata), cancel)
        if not result.ok:
            raise RuntimeError(f"PGI preparation failed: {result.message}")

    def hand_status(self):
        response = self._pgi_reading()
        row = response.hand
        if (response.fault or row.initialization_raw != 1 or row.io_mode_raw != 0
                or row.force_setpoint_percent != self.pgi.force_setpoint_percent
                or row.speed_setpoint_percent != self.pgi.speed_setpoint_percent
                or row.grip_status_raw not in (0, 1, 2)
                or not 0 <= row.position_raw <= 1000 or not 0 <= row.target_position_raw <= 1000):
            reason = (f"PGI status: {response.fault}" if response.fault
                      else "PGI feedback outside the configured grasp limits")
            raise RuntimeError(
                f"{reason} target_position_raw={row.target_position_raw} position_raw={row.position_raw} "
                f"grip_status_raw={row.grip_status_raw}")
        if row.grip_status_raw == 1 and row.position_raw != row.target_position_raw:
            raise RuntimeError("PGI is idle away from its target")
        if row.grip_status_raw == 2 and row.position_raw < row.target_position_raw:
            raise RuntimeError("PGI contact below its closing target")
        return {
            "initialization_raw": row.initialization_raw, "io_mode_raw": row.io_mode_raw,
            "position_raw": row.position_raw, "grip_status_raw": row.grip_status_raw,
            "configuration": {"force_setpoint_percent": row.force_setpoint_percent,
                              "target_position_raw": row.target_position_raw,
                              "speed_setpoint_percent": row.speed_setpoint_percent},
        }
