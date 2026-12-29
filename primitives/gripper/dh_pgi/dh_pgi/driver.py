# SPDX-License-Identifier: MulanPSL-2.0
"""DH PGI gripper with metric opening control and measured contact feedback."""
import os

import dh_pgi_pb2
import gripper_pb2
import grpc
from pgi_hand.motion import MotionRejected, opening_width_m
from pgi_hand.protocol import CommandRejected
from robonix_api import Err, Ok, Primitive
from robonix_device_guard import Busy, Unavailable

from .hardware import Hardware, detail


if __name__ == "__main__":
    os.environ["ROBONIX_PROVIDER_BIND_HOST"] = "127.0.0.1"
    os.environ["ROBONIX_ADVERTISE_HOST"] = "127.0.0.1"

gripper = Primitive(id="dh_pgi", namespace="robonix/primitive/gripper")
hardware = Hardware()


def _lifecycle(action, *args):
    try:
        action(*args)
        return Ok()
    except Exception as error:
        return Err(detail(error))


@gripper.on_init
def initialize(config):
    return _lifecycle(hardware.initialize, config)


@gripper.on_activate
def activate():
    return _lifecycle(hardware.activate)


@gripper.on_deactivate
def deactivate():
    return _lifecycle(hardware.deactivate)


@gripper.on_shutdown
def shutdown():
    return _lifecycle(hardware.deactivate)


def _abort(context, error):
    if isinstance(error, Busy):
        code = grpc.StatusCode.RESOURCE_EXHAUSTED
    elif isinstance(error, Unavailable):
        code = grpc.StatusCode.FAILED_PRECONDITION
    else:
        code = grpc.StatusCode.ABORTED
    context.abort(code, detail(error))


@gripper.grpc("robonix/primitive/gripper/dh_pgi/prepare")
def prepare(request, context):
    try:
        hardware.prepare(request.session_id, context)
    except (MotionRejected, CommandRejected, ValueError, Busy, Unavailable) as error:
        return dh_pgi_pb2.Prepare_Response(ok=False, message=detail(error))
    except Exception as error:
        _abort(context, error)
    return dh_pgi_pb2.Prepare_Response(ok=True)


@gripper.grpc("robonix/primitive/gripper/move")
def move(request, context):
    if request.relative_speed != 0:
        return gripper_pb2.Move_Response(ok=False, message="PGI requires the default relative_speed of 0")
    try:
        hardware.move(request.opening_width_m, context)
    except (MotionRejected, CommandRejected, ValueError, Busy, Unavailable) as error:
        return gripper_pb2.Move_Response(ok=False, message=detail(error))
    except Exception as error:
        _abort(context, error)
    return gripper_pb2.Move_Response(ok=True)


@gripper.grpc("robonix/primitive/gripper/info")
def info(request, context):
    try:
        settings = hardware.settings
    except Unavailable as error:
        return gripper_pb2.GetGripperInfo_Response(ok=False, message=detail(error))
    return gripper_pb2.GetGripperInfo_Response(
        ok=True, opening_width_range_valid=True,
        min_opening_width_m=settings.min_opening_width_m, max_opening_width_m=settings.max_opening_width_m)


def _stamp(message, sample):
    message.stamp.sec, message.stamp.nanosec = divmod(sample.stamp_ns, 1_000_000_000)
    return message


def _state(sample):
    msg = _stamp(gripper_pb2.GripperState(), sample)
    hand = sample.hand
    if hand["initialization_raw"] != 1 or not 0 <= hand["position_raw"] <= 1000:
        return msg
    msg.opening_width_m = opening_width_m(hand["position_raw"], sample.settings)
    msg.opening_width_valid = True
    status = hand["grip_status_raw"]
    if status == 0:
        msg.motion_state = gripper_pb2.MotionState.MOVING
    elif status in (1, 2):
        msg.motion_state = gripper_pb2.MotionState.STOPPED
        msg.grasp_state = (gripper_pb2.GraspState.HOLDING if status == 2
                           else gripper_pb2.GraspState.NOT_HOLDING)
    return msg


@gripper.grpc("robonix/primitive/gripper/get_state")
def get_state(request, context):
    try:
        sample = hardware.status()
    except Exception as error:
        return gripper_pb2.GetGripperState_Response(ok=False, message=detail(error))
    return gripper_pb2.GetGripperState_Response(
        ok=True, state=_state(sample), faults=[sample.fault] if sample.fault else [])


@gripper.grpc("robonix/primitive/gripper/dh_pgi/status")
def status(request, context):
    try:
        sample = hardware.status(request.session_id)
        return _stamp(dh_pgi_pb2.GetStatus_Response(
            session_id=sample.session_id, hand=dh_pgi_pb2.PGIState(**sample.hand),
            fault=sample.fault), sample)
    except Exception as error:
        _abort(context, error)


@gripper.grpc("robonix/primitive/gripper/state")
def state(request, context):
    try:
        session = hardware.session()
        while context.is_active():
            try:
                yield _state(hardware.status(session))
            except Busy:
                pass  # Never substitute an earlier acquisition for a busy port.
            if hardware.wait(.2):
                return
    except Exception as error:
        _abort(context, error)


if __name__ == "__main__":
    gripper.run()
