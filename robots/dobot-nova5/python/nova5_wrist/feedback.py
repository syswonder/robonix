# SPDX-License-Identifier: MulanPSL-2.0
"""Read actual flange feedback on the same monotonic clock as the camera."""
from contextlib import contextmanager
import os

import atlas_pb2
import atlas_pb2_grpc
import dobot_nova_pb2
import grpc
from handeye.capture import CaptureStability, DEFAULT_STATIONARITY


def _channel(endpoint):
    host, _, port = endpoint.rpartition(":")
    if host != "127.0.0.1" or not port.isascii() or not port.isdigit() or not 0 < int(port) < 65536:
        raise ValueError("Wrist capture requires a same-host 127.0.0.1 endpoint")
    return grpc.insecure_channel(
        endpoint, options=(("grpc.enable_http_proxy", 0), ("grpc.enable_retries", 0))
    )


@contextmanager
def binding(provider_id, contract, consumer_id):
    with _channel(os.environ.get("ROBONIX_ATLAS", "127.0.0.1:50051")) as channel:
        atlas = atlas_pb2_grpc.AtlasStub(channel)
        response = atlas.ConnectCapability(atlas_pb2.ConnectCapabilityRequest(
            consumer_id=consumer_id,
            provider_id=provider_id, contract_id=contract,
            transport=atlas_pb2.TRANSPORT_GRPC,
        ), timeout=3)
        try:
            with _channel(response.endpoint) as provider:
                yield provider
        finally:
            atlas.DisconnectCapability(
                atlas_pb2.DisconnectCapabilityRequest(channel_id=response.channel_id), timeout=1
            )


class ArmFeedback:
    """Pin the whole exposure window to one activation of the arm provider."""

    def __init__(self, stub, *, include_joints=False):
        self.include_joints = include_joints
        self.stub = stub
        self.session_id = ""
        self._speed_anchor = None

    def read_idle(self, after_sequence=None):
        if after_sequence is not None and not self.session_id:
            raise ValueError("Read current arm feedback before its history")
        response = self.stub.GetStatus(dobot_nova_pb2.GetStatus_Request(
            after_sequence=-1 if after_sequence is None else after_sequence,
            session_id=self.session_id, include_joints=self.include_joints,
        ), timeout=3)
        if not response.session_id or (self.session_id and self.session_id != response.session_id):
            raise ValueError("Arm feedback session changed")
        if response.busy or response.fault:
            raise ValueError("Arm is busy or locked out")
        if after_sequence is None and len(response.arm_samples) != 1:
            raise ValueError("Expected one current feedback sample")
        self.session_id = response.session_id
        observations = []
        for row in response.arm_samples:
            if (row.mode not in (4, 5) or row.enabled != (row.mode == 5)
                    or row.error or not row.capture_idle):
                raise ValueError("Arm is not idle for capture")
            observations.append({
                "sequence": row.sequence, "received_at": row.received_at,
                "controller_timestamp": row.controller_timestamp,
                "flange_pose_mm_deg": list(row.flange_pose_mm_deg),
                "state": {"mode": row.mode, "enabled": row.enabled,
                          "capture_idle": row.capture_idle, "stationary": row.stationary,
                          "tcp_linear_mm_s": list(row.tcp_linear_mm_s),
                          "joint_position_deg": list(row.joint_position_deg),
                          "joint_speed_deg_s": list(row.joint_speed_deg_s),
                          "error": row.error},
            })
        return observations

    def capture_feedback(self, after_sequence=None, *, for_stop=False):
        if after_sequence is not None and self._speed_anchor is None:
            raise ValueError("Read current arm feedback before its history")
        observations = self.read_idle(after_sequence)
        for row in observations:
            state = row["state"]
            if after_sequence is None:
                self._speed_anchor = row["received_at"]
            if not for_stop and row["received_at"] - self._speed_anchor > CaptureStability.max_gap_s:
                raise ValueError("No fresh arm feedback within speed limits during capture")
            if state["stationary"] or (self.include_joints and len(state["tcp_linear_mm_s"]) == 3
                                      and DEFAULT_STATIONARITY.joints_quiet(state["joint_speed_deg_s"])):
                self._speed_anchor = row["received_at"]
        return observations
