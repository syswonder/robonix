# SPDX-License-Identifier: MulanPSL-2.0
"""Read actual flange feedback on the same monotonic clock as the camera."""
from contextlib import contextmanager
import os

from nova5_wrist.feedback import ArmFeedback, binding
from robonix_contracts_pb2_grpc import RobonixPrimitiveArmDobotNovaStatusStub


@contextmanager
def arm_feedback(provider_id):
    consumer = os.environ.get("RBNX_INSTANCE_NAME", "nova5_wrist_rgb")
    with binding(provider_id, "robonix/primitive/arm/dobot_nova/status", consumer) as channel:
        yield ArmFeedback(RobonixPrimitiveArmDobotNovaStatusStub(channel), include_joints=True)
