"""Typed MCP tools, gRPC lifecycle and no arm/ROS dependency."""

from __future__ import annotations

import asyncio
import time
import json
from pathlib import Path

from robonix_api import Err, Ok, Primitive
from tg9801_mcp import (
    Info_Request,
    Info_Response,
    GetState_Request,
    GetState_Response,
    Open_Request,
    Open_Response,
    Close_Request,
    Close_Response,
    Grip_Request,
    Grip_Response,
    SetParameters_Request,
    SetParameters_Response,
    MovePosition_Request,
    MovePosition_Response,
    WaitForState_Request,
    WaitForState_Response,
)

from .controller import Controller
from gripper_mcp import (
    GetGripperInfo_Request as StandardInfo_Request,
    GetGripperInfo_Response as StandardInfo_Response,
    Open_Request as StandardOpen_Request,
    Open_Response as StandardOpen_Response,
    Grip_Request as StandardGrip_Request,
    Grip_Response as StandardGrip_Response,
)

provider = Primitive(
    id="robonix.primitive.hkv.tg9801.gripper",
    namespace="robonix/primitive/tg9801",
    pkg_root=Path(__file__).resolve().parent.parent,
)
controller: Controller | None = None


async def invoke(response_type, method, *args, trial=False):
    try:
        if controller is None:
            raise RuntimeError("TG9801 provider not initialized")
        if (
            method in ("command", "parameters")
            and controller.config["pick_trial"] != trial
        ):
            raise RuntimeError(
                "Gripper write path does not match the active deployment"
            )
        result = await asyncio.to_thread(getattr(controller, method), *args)
        return response_type(
            ok=True,
            message="See result_json; command transmission is not completion",
            result_json=json.dumps(result, ensure_ascii=False, allow_nan=False),
        )
    except Exception as error:
        return response_type(ok=False, message=str(error), result_json="{}")


@provider.mcp("robonix/primitive/tg9801/get_state")
async def get_state(req: GetState_Request) -> GetState_Response:
    """Read measured TG9801 position_raw 0..1000, moving, holding, protocol-specific status and available errors. Raw position direction is uncalibrated. Only holding=true reports device-confirmed stable grip; no arm motion."""
    return await invoke(GetState_Response, "state")


@provider.mcp("robonix/primitive/tg9801/close")
async def close_gripper(req: Close_Request) -> Close_Response:
    """Close TG9801 using adaptive grasp, equivalent to grip. speed=0/force_percent=0 use defaults. A close command does not prove an object is held; read measured state. Never move Nova2 for a gripper-only request."""
    return await invoke(
        Close_Response, "command", "close", req.speed, req.force_percent
    )


@provider.mcp("robonix/primitive/tg9801/set_parameters")
async def set_parameters(req: SetParameters_Request) -> SetParameters_Response:
    """Set TG9801 provider runtime defaults for NEXT commands only; does not write hardware or alter current holding force. Zero keeps current default. speed raw 200..max, force_percent 1..max, NOT N. Restart restores manifest defaults."""
    return await invoke(
        SetParameters_Response, "parameters", req.speed, req.force_percent
    )


@provider.mcp("robonix/primitive/tg9801/move_position")
async def move_position(req: MovePosition_Request) -> MovePosition_Response:
    """Optional TG9801 force-position mode target in RAW 0..1000, NOT mm or normalized width. Disabled until position_control_enabled=true after manual endpoint/direction checks. speed/force zero use defaults. Query measured state; no arm motion."""
    return await invoke(
        MovePosition_Response,
        "command",
        "move_position",
        req.speed,
        req.force_percent,
        req.position_raw,
    )


@provider.mcp("robonix/primitive/tg9801/wait_for_state")
async def wait_for_state(req: WaitForState_Request) -> WaitForState_Response:
    """Poll TG9801 only, requiring 3 matching measured samples. condition=holding, idle, or not_moving; timeout_s=0 selects 5s, maximum 10s. Timeout does NOT stop or reverse jaws. idle/not_moving never proves full opening or successful grasp."""
    return await invoke(
        WaitForState_Response, "wait_for_state", req.condition, req.timeout_s or 5
    )


@provider.grpc("robonix/primitive/gripper/get_state")
def measured_state(request, context):
    from gripper_pb2 import GetGripperState_Response
    try:
        raw = controller.pick_state()
        reply = GetGripperState_Response(ok=True, faults=raw["faults"])
        state = reply.state
        stamp = int(raw["sampled_at_unix_s"] * 1e9)
        state.stamp.sec, state.stamp.nanosec = divmod(stamp, 10**9)
        state.grasp_state = {True: 2, False: 1}.get(raw["holding"], 0)
        state.motion_state = {True: 1, False: 2}.get(raw["moving"], 0)
        return reply
    except Exception as exc:
        return GetGripperState_Response(ok=False, message=str(exc))


@provider.grpc("robonix/primitive/gripper/state")
def state_stream(request, context):
    while context.is_active():
        response = measured_state(request, context)
        if not response.ok or response.faults:
            raise RuntimeError("DEVICE_FAULT: measured gripper feedback unavailable")
        yield response.state
        time.sleep(0.2)


@provider.mcp("robonix/primitive/gripper/info")
async def standard_info(req: StandardInfo_Request) -> StandardInfo_Response:
    return StandardInfo_Response(
        ok=controller is not None,
        message="" if controller else "Not initialized",
        grip_effort_configurable=False,
        move_speed_configurable=False,
        grip_speed_configurable=False,
        open_speed_configurable=False,
        opening_width_range_valid=False,
        gripping_force_range_valid=False,
        grip_with_expected_object_width_supported=False,
        grip_without_expected_object_width_supported=True,
    )


@provider.mcp("robonix/primitive/gripper/open")
async def standard_open(req: StandardOpen_Request) -> StandardOpen_Response:
    try:
        if controller is None:
            raise ValueError("Not initialized")
        if req.relative_speed != 0:
            raise ValueError("Non-default relative speed is unsupported")
        await asyncio.to_thread(controller.command, "open", 0, 0)
        return StandardOpen_Response(ok=True, message="Accepted; poll measured state")
    except Exception as error:
        return StandardOpen_Response(ok=False, message=str(error))


@provider.mcp("robonix/primitive/gripper/grip")
async def standard_grip(req: StandardGrip_Request) -> StandardGrip_Response:
    try:
        if controller is None:
            raise ValueError("Not initialized")
        if (
            req.relative_speed != 0
            or req.relative_effort != 0
            or req.expected_object_width_valid
        ):
            raise ValueError("Only configured adaptive grip defaults are supported")
        await asyncio.to_thread(controller.command, "grip", 0, 0)
        return StandardGrip_Response(ok=True, message="Accepted; poll measured state")
    except Exception as error:
        return StandardGrip_Response(ok=False, message=str(error))


@provider.on_init
def initialize(config):
    global controller
    try:
        controller = Controller(config)
        return Ok()
    except Exception as error:
        return Err(str(error))


@provider.on_activate
def activate():
    try:
        if controller is None:
            raise RuntimeError("Initialize TG9801 first")
        controller.start()
        return Ok()
    except Exception as error:
        if controller:
            controller.close()
        return Err(str(error))


@provider.on_deactivate
def deactivate():
    if controller:
        controller.close()
    return Ok()


@provider.on_shutdown
def shutdown():
    global controller
    if controller:
        controller.close()
        controller = None
    return Ok()


if __name__ == "__main__":
    provider.run()
