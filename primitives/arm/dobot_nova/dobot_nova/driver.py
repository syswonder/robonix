# SPDX-License-Identifier: MulanPSL-2.0
"""Dobot Nova arm with measured TCP, joint and flange feedback."""
import os

import grpc
import dobot_nova_pb2
import geometry_msgs_pb2
import sensor_msgs_pb2
from google.protobuf.empty_pb2 import Empty
from robonix_api import Err, Ok, Primitive

from .guard import Busy, Unavailable
from .hardware import Cancelled, Hardware, error_detail


# The API reads the bind address when it constructs a primitive.
if __name__ == "__main__":
    os.environ["ROBONIX_PROVIDER_BIND_HOST"] = "127.0.0.1"
    os.environ["ROBONIX_ADVERTISE_HOST"] = "127.0.0.1"

arm = Primitive(id="dobot_nova", namespace="robonix/primitive/arm")
hardware = Hardware()


def _lifecycle(action, *args):
    try:
        action(*args)
    except Exception as error:
        return Err(error_detail(error))
    return Ok()


@arm.on_init
def initialize(config):
    return _lifecycle(hardware.initialize, config)


@arm.on_activate
def activate():
    return _lifecycle(hardware.activate)


@arm.on_deactivate
def deactivate():
    return _lifecycle(hardware.deactivate)


@arm.on_shutdown
def shutdown():
    return _lifecycle(hardware.deactivate)


def _abort(context, error):
    if isinstance(error, Busy):
        code = grpc.StatusCode.RESOURCE_EXHAUSTED
    elif isinstance(error, Cancelled):
        code = grpc.StatusCode.CANCELLED
    elif isinstance(error, Unavailable):
        code = grpc.StatusCode.FAILED_PRECONDITION
    elif isinstance(error, ValueError):
        code = grpc.StatusCode.INVALID_ARGUMENT
    else:
        code = grpc.StatusCode.ABORTED
    context.abort(code, error_detail(error))


@arm.grpc("robonix/primitive/arm/pos_command")
def pos_command(requests, context):
    """Accept one target per closed stream and acknowledge verified arrival."""
    try:
        session = hardware.session()
        iterator = iter(requests)
        pose = next(iterator, None)
        if pose is None or next(iterator, None) is not None:
            raise ValueError("Send exactly one TCP pose and close the command stream")
        hardware.move_tcp([pose.position.x, pose.position.y, pose.position.z],
                          [pose.orientation.x, pose.orientation.y,
                           pose.orientation.z, pose.orientation.w], context, session=session)
    except Exception as error:
        _abort(context, error)
    return Empty()


def _stream(context, sample):
    try:
        session = hardware.session()
        while context.is_active():
            yield sample(session)
            if hardware.wait(.05):
                break
    except Exception as error:
        _abort(context, error)


def _pose(session):
    xyz, xyzw = hardware.tcp_sample(session)
    return geometry_msgs_pb2.Pose(
        position=geometry_msgs_pb2.Point(x=xyz[0], y=xyz[1], z=xyz[2]),
        orientation=geometry_msgs_pb2.Quaternion(x=xyzw[0], y=xyzw[1], z=xyzw[2], w=xyzw[3]))


@arm.grpc("robonix/primitive/arm/end_pose")
def end_pose(request, context):
    yield from _stream(context, _pose)


def _joints(session):
    positions, velocities, _ = hardware.joint_sample(session)
    state = sensor_msgs_pb2.JointState(
        name=[f"joint{index}" for index in range(1, 7)],
        position=positions, velocity=velocities)
    # The controller clock has no verified Unix epoch mapping.
    state.header.frame_id = "base_link"
    return state


@arm.grpc("robonix/primitive/arm/joint_states")
def joint_states(request, context):
    yield from _stream(context, _joints)


@arm.grpc("robonix/primitive/arm/dobot_nova/status")
def status(request, context):
    try:
        snapshot = hardware.status(request.after_sequence, request.session_id)
        vectors = ("tcp_linear_mm_s", "joint_position_deg", "joint_speed_deg_s") if request.include_joints else ()
        rows = [dobot_nova_pb2.Feedback(
            sequence=row["sequence"], received_at=row["received_at"],
            controller_timestamp=row["controller_timestamp"],
            flange_pose_mm_deg=row["flange_pose_mm_deg"],
            mode=row["state"]["mode"], enabled=row["state"]["enabled"],
            stationary=row["state"]["stationary"], error=row["state"]["error"],
            capture_idle=row["state"]["capture_idle"],
            **{field: row["state"].get(field, ()) for field in vectors})
            for row in snapshot["arm_samples"]]
        return dobot_nova_pb2.GetStatus_Response(
            session_id=snapshot["session_id"], arm_samples=rows,
            busy=snapshot["busy"], fault=snapshot["fault"])
    except Exception as error:
        _abort(context, error)


if __name__ == "__main__":
    arm.run()
