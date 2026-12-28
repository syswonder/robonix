"""Package-local lifecycle entry; no sibling workspace imports."""

import asyncio
import importlib
from pathlib import Path
from robonix_api import Err, Ok, Service
from .motion import ArmManipulation
from .wire import AtlasClient

provider = Service(
    id="arm_manipulation",
    namespace="robonix/service/arm_manipulation",
    pkg_root=Path(__file__).resolve().parents[1],
)
component = None
client = None


@provider.on_init
def initialize(config):
    global component, client
    try:
        if config.get("arm_protocol", "standard") != "standard" or "robot_description_provider_id" in config:
            raise ValueError("INVALID_CONFIG: use standard arm RPCs and workcell.robot_model")
        bindings = {"arm": config["arm_provider_id"]}
        bindings["arm_state_max_age_s"] = config.get("arm_state_max_age_s", 2.0)
        client = AtlasClient(provider, bindings)
        component = ArmManipulation(config, client)
        return Ok()
    except Exception as error:
        return Err(str(error))


@provider.on_activate
def activate():
    return Ok() if component is not None else Err("Provider must be initialized")


@provider.on_shutdown
@provider.on_deactivate
def shutdown():
    if component is not None:
        component.close()
    if client is not None:
        client.close()
    return Ok()


TOOLS = {
    "ensure_ready": (
        "Exchange",
        "Check arm readiness; optionally enable once through the configured standard arm primitive and verify measured ready/stationary feedback. auto_enable (default false), timeout_s (default 10). Does not move, clear faults or switch control modes.",
    ),
    "inspect": (
        "Empty",
        "Read measured arm readiness, capabilities and configured motion backend, including named_motion_constraints_supported; no enabling or movement.",
    ),
    "plan_motion": (
        "Exchange",
        "Check the supplied poses/segments with the configured backend; returns the actual check level. No movement.",
    ),
    "move_to_pose": (
        "Exchange",
        "Start a configured free/linear move to an SI base-frame pose. Poll status; command acceptance is not arrival.",
    ),
    "move_to_joints": (
        "Exchange",
        "Start an SI joint-target move using the configured arm. Poll status to measured completion.",
    ),
    "move_to_named": (
        "Exchange",
        "Move to a taught joint target. Optional clearance constraint and minimum_motion_check. The service plans clearance, then verifies final joint angles without target IK. Poll the SAME operation_id through every segment; status phase shows progress.",
    ),
    "status": (
        "Exchange",
        "Read the specified asynchronous motion operation; failures may include error_code and diagnostics.",
    ),
    "stop": (
        "Empty",
        "Explicitly stop the arm and verify measured stationary feedback. Does not stop or release the end effector.",
    ),
    "cancel": (
        "Exchange",
        "Cancel the specified active motion and confirm its final status.",
    ),
}


TYPES = {"inspect":"Inspect","ensure_ready":"EnsureReady","plan_motion":"PlanMotion","move_to_pose":"MoveToPose","move_to_named":"MoveToNamed","move_to_joints":"MoveToJoints","status":"Status","cancel":"Cancel","stop":"Stop"}
CANONICAL = {"detect": "detect_object", "plan": "grasp_request"}


def register(tool, description):
    from .protocol import invoke
    method = CANONICAL.get(tool, tool)
    types = importlib.import_module("arm_motion_mcp")
    response = getattr(types, TYPES[method] + "_Response")

    async def handler(request):
        try:
            result = await asyncio.to_thread(invoke, component, tool, request.to_dict())
            return response.from_dict({**result, "ok": True})
        except Exception as exc:
            code = str(exc).partition(":")[0]
            return response(ok=False, error_code=code if code.isupper() else "SERVICE_ERROR", message=str(exc))

    handler.__name__ = method
    handler.__annotations__ = {"request": getattr(types, TYPES[method] + "_Request"), "return": response}
    provider.mcp("robonix/service/manipulation/" + method, description=description)(handler)


for name, (_, description) in TOOLS.items():
    register(name, description)

if __name__ == "__main__":
    provider.run()
