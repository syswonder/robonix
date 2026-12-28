"""Package-local lifecycle entry; no sibling workspace imports."""

import asyncio
import importlib
import json
from pathlib import Path
from robonix_api import Err, Ok, Service
from .planner import GraspPlanning
from .wire import respond

provider = Service(
    id="grasp_planning",
    namespace="robonix/service/grasp_planning",
    pkg_root=Path(__file__).resolve().parents[1],
)
component = None


@provider.on_init
def initialize(config):
    global component
    try:
        component = GraspPlanning(config, None)
        return Ok()
    except Exception as error:
        return Err(str(error))


@provider.on_activate
def activate():
    return Ok() if component is not None else Err("Provider must be initialized")


@provider.on_shutdown
@provider.on_deactivate
def shutdown():
    return Ok()


def dispatch(tool, request):
    if component is None:
        raise RuntimeError("Provider must be initialized")
    handler = getattr(component, tool)
    return (
        handler(json.loads(request.request_json))
        if hasattr(request, "request_json")
        else handler()
    )


TOOLS = {
    "plan": (
        "Exchange",
        "Compute grasp candidates from supplied observation, detection and profile_id. Returns geometry and ordered paths; does not move hardware or prove reachability.",
    ),
    "plan_place": (
        "Exchange",
        "Compute a release pose from supplied observation/detection and configured release height. No hardware movement.",
    ),
}


TYPES = {"grasp_request":"GraspRequest","plan_place":"PlanPlace"}
CANONICAL = {"detect": "detect_object", "plan": "grasp_request"}


def register(tool, description):
    from .protocol import invoke
    method = CANONICAL.get(tool, tool)
    types = importlib.import_module("grasp_recipe_mcp")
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
    provider.mcp("robonix/service/perception/grasp_pose/" + method, description=description)(handler)

    if method != tool:
        legacy = importlib.import_module("pick_pilot_mcp")

        async def compat(request):
            return await respond(legacy.Exchange_Response, dispatch, tool, request)

        compat.__name__ = tool
        compat.__annotations__ = {"request": legacy.Exchange_Request, "return": legacy.Exchange_Response}
        provider.mcp("robonix/service/grasp_planning/" + tool, description=description)(compat)


for name, (_, description) in TOOLS.items():
    register(name, description)

if __name__ == "__main__":
    provider.run()
