#!/usr/bin/env python3
"""Send Y20W motion and posture requests through their Robonix contracts."""

import json
import logging

import chassis_pb2
import grpc
import quadruped_pb2
import robonix_contracts_pb2_grpc as rpc
from chassis_control_mcp import Move_Request, Move_Response
from robonix_api import ATLAS, Ok, Skill, Transport


skill = Skill(id="chassis_control", namespace="robonix/skill/chassis_control")
log = logging.getLogger("chassis_control")
POSTURES = {1: "crouch", 2: "stand", 3: "dance"}
_active = False


@skill.on_init
def init(cfg: dict):
    return Ok()


@skill.on_activate
def activate():
    global _active
    _active = True
    return Ok()


@skill.on_deactivate
@skill.on_shutdown
def deactivate():
    global _active
    _active = False
    return Ok()


def call_chassis_primitive(req, timeout_sec=5.0):
    contract = "robonix/primitive/chassis/move"
    if req.state:
        if req.state not in POSTURES or req.linear_x or req.linear_y or req.angular_z:
            raise ValueError("posture commands require a known state and zero velocity")
        contract = "robonix/primitive/quadruped/posture"

    provider = ATLAS.find_unique_capability(
        contract_id=contract, transport=Transport.GRPC, provider_id="chassis_lcm"
    )
    with skill.connect_capability(provider, contract, Transport.GRPC) as binding:
        with grpc.insecure_channel(binding.endpoint, options=[("grpc.enable_http_proxy", 0)]) as channel:
            if req.state:
                response = rpc.RobonixPrimitiveQuadrupedPostureStub(channel).SetPosture(
                    quadruped_pb2.SetPosture_Request(posture_name=POSTURES[req.state]),
                    timeout=timeout_sec,
                )
                return Move_Response(accepted=response.success, message=response.message)
            command = chassis_pb2.MoveCommand(
                linear_x=req.linear_x, linear_y=req.linear_y,
                angular_z=req.angular_z, duration_sec=req.duration_sec,
            )
            response = rpc.RobonixPrimitiveChassisMoveStub(channel).ExecuteMoveCommand(
                chassis_pb2.ExecuteMoveCommand_Request(command=command), timeout=timeout_sec,
            )
            status = response.status.data
            return Move_Response(accepted=json.loads(status)["status"] == "accepted", message=status)


@skill.mcp(
    "robonix/skill/chassis_control/move",
    description=(
        "Use state=0 for planar velocity (positive x forward, y left, yaw left). "
        "Zero velocity stops the chassis. For zero-velocity posture commands "
        "use state=1 to crouch, 2 to stand or 3 for the Y20W dance preset."
    ),
)
def move(req: Move_Request) -> Move_Response:
    if not _active:
        return Move_Response(accepted=False, message="chassis_control is inactive")
    try:
        return call_chassis_primitive(req)
    except Exception as exc:
        log.warning("Chassis request failed: %s", exc)
        return Move_Response(accepted=False, message=str(exc))


if __name__ == "__main__":
    skill.run()
