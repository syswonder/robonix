"""Package-local lifecycle entry; no sibling workspace imports."""

import importlib
import asyncio
import inspect
import ipaddress
import json
import os
from pathlib import Path
from mcp.server.fastmcp import FastMCP
from mcp.server.transport_security import TransportSecuritySettings
from robonix_api import Err, Ok, Skill
from .async_protocol import operation_fields, operation_key
from .tasks import PickTasks
from .wire import AtlasClient, respond

os.environ.setdefault("ROBONIX_PROVIDER_BIND_HOST", "127.0.0.1")

provider = Skill(
    id="pick",
    namespace="robonix/skill/pick",
    pkg_root=Path(__file__).resolve().parents[1],
)
component = None
client = None


class PickMCP(FastMCP):
    async def call_tool(self, name, arguments):
        # FastMCP drops unknown arguments. Never silently discard an old
        # caller's request to hold an object instead of placing it.
        if name in ("pick", "place"):
            inspect.signature(pick if name == "pick" else place).bind(**arguments)
        return await super().call_tool(name, arguments)


# One MCP status/cancel tool serves all contract aliases. The public low-level
# app API permits optional run_id AND legacy operation_id; the core's generated
# message shim currently makes every input field mandatory.
bind_host = os.environ["ROBONIX_PROVIDER_BIND_HOST"]
app = PickMCP("pick", transport_security=TransportSecuritySettings(
    enable_dns_rebinding_protection=ipaddress.ip_address(bind_host).is_loopback,
    allowed_hosts=["127.0.0.1:*", "localhost:*", "[::1]:*"],
))
provider.use_mcp_app(app)

OPERATION_SCHEMA = {
    "type": "object",
    "properties": {"run_id": {"type": "string"}, "operation_id": {"type": "string"}},
    "additionalProperties": False,
}

def declare_async_contracts():
    types = importlib.import_module("pick_pilot_mcp")
    for action, message in (("pick", "Pick"), ("place", "Place")):
        schema = getattr(types, message + "_Request").json_schema()
        schema["required"] = [name for name in schema.get("required", []) if name != "profile_id"]
        schema["properties"]["profile_id"]["default"] = ""
        schema["properties"]["request_id"]["description"] = (
            f"For a new task, copy request_ids.{action} from a fresh destinations() call. "
            "Correlation only. Each accepted submission starts a new task. Do not retransmit."
        )
        schema["additionalProperties"] = False
        provider.declare_mcp(
            "robonix/skill/pick/" + action, provider.mcp_endpoint,
            input_schema_json=json.dumps(schema), description=TOOLS[action][1],
        )
    for action in ("", "pick/", "place/", "home/"):
        for method in ("status", "cancel"):
            provider.declare_mcp(
                "robonix/skill/pick/" + action + method,
                provider.mcp_endpoint,
                input_schema_json=json.dumps(OPERATION_SCHEMA),
                description=f"Executor async {method} for the current task only. Use run_id or legacy operation_id.",
            )


@provider.on_init
def initialize(config):
    global component, client
    try:
        bindings = {
            group: config[key]
            for group, key in {
                "detector": "object_detect_for_arm_provider_id",
                "planner": "grasp_planning_provider_id",
                "motion": "arm_manipulation_provider_id",
                "gripper": "end_effector_provider_id",
                "hand": "end_effector_provider_id",
            }.items()
        }
        client = AtlasClient(provider, bindings)
        component = PickTasks(config, client)
        declare_async_contracts()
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
        component.shutdown()
    if client is not None:
        client.close()
    return Ok()


def _meaningful_pose_json(value):
    text = (value or "").strip()
    if not text:
        return ""
    try:
        parsed = json.loads(text)
    except ValueError:
        return text
    if parsed is None or parsed == {} or parsed == []:
        return ""
    return text


def invoke_skill(component, tool, request):
    if tool == "destinations":
        return component.destinations()
    values = request.to_dict()
    request_id = values.pop("request_id").strip()
    if not request_id:
        raise ValueError("request_id is required for pick, place and home")
    if tool == "pick" and not 1 <= len(request.object_description.strip()) <= 200:
        raise ValueError("object_description must have 1 to 200 characters")
    if tool == "place":
        values["destination"] = (values.get("destination") or "").strip()
        values["pose_json"] = _meaningful_pose_json(values.get("pose_json"))
        if bool(values["destination"]) == bool(values["pose_json"]):
            raise ValueError(
                "Provide exactly one of destination or pose_json "
                f"(destination={values['destination']!r}, "
                f"pose_json={values['pose_json']!r})"
            )
    return component.submit(tool, request_id, values)


def dispatch(tool, request):
    if component is None:
        raise RuntimeError("Provider must be initialized")
    return invoke_skill(component, tool, request)


TOOLS = {
    "pick": (
        "Pick",
        "For each new pick, call destinations() first and copy request_ids.pick exactly as request_id. "
        "Check profile_execution for the selected profile. With auto_place=true, a single pick "
        "places at the default destination and returns home. Otherwise lift and hold. Do not add "
        "extra actions or override the policy. If the request conflicts with the policy, ask before "
        "moving. Request IDs do not prevent repeated execution. Omit profile_id for the deployment default. "
        "Executor waits for the whole task; never retry an uncertain physical action.",
    ),
    "place": (
        "Place",
        "Place a confirmed held object at a destination or pose_json (only one nonempty). "
        "Standalone place does not return home. Use destinations().request_ids.place for a new task; omit profile_id to retain "
        "the current grasp profile or use the deployment default after restart. Never retransmit.",
    ),
    "home": (
        "Home",
        "Move the empty, stationary tool to a taught joint target. Use destinations().request_ids.home for a new task and "
        "pose_name home or blank. Never retransmit or release an object to satisfy this request.",
    ),
    "destinations": (
        "Destinations",
        "Get fresh request_ids for pick, place and home before each new task. Read profile_execution, "
        "invocation_policy, automatic_actions, default_profile_id, available_profile_ids and destinations without motion. "
        "Check for conflicting requests BEFORE starting.",
    ),
}


def register(tool, message, description):
    types = importlib.import_module("pick_pilot_mcp")
    response_type = getattr(types, message + "_Response")

    async def handler(request):
        return await execute_action(tool, request, response_type)

    handler.__name__ = tool
    handler.__annotations__ = {
        "request": getattr(types, message + "_Request"),
        "return": response_type,
    }
    provider.mcp("robonix/skill/pick" + "/" + tool, description=description)(handler)


async def execute_action(tool, request, response_type):
    if tool == "destinations":
        return await respond(response_type, dispatch, tool, request)
    # Rejected initial calls must not poll a previous run.
    operation = await asyncio.to_thread(dispatch, tool, request)
    if not operation.get("operation_id"):
        raise RuntimeError("ASYNC_PROTOCOL_ERROR: accepted operation has no run_id")
    return response_type(**operation_fields(operation))


for name in ("home", "destinations"):
    message, description = TOOLS[name]
    register(name, message, description)


@app.tool(description=TOOLS["pick"][1])
async def pick(object_description: str, request_id: str, profile_id: str = "") -> dict:
    types = importlib.import_module("pick_pilot_mcp")
    request = types.Pick_Request(object_description=object_description, request_id=request_id,
                                 profile_id=profile_id)
    return (await execute_action("pick", request, types.Pick_Response)).to_dict()


@app.tool(description=TOOLS["place"][1])
async def place(destination: str, request_id: str, pose_json: str, profile_id: str = "") -> dict:
    types = importlib.import_module("pick_pilot_mcp")
    request = types.Place_Request(destination=destination, request_id=request_id, profile_id=profile_id,
                                  pose_json=pose_json)
    return (await execute_action("place", request, types.Place_Response)).to_dict()


@app.tool(description="Executor polls the current task by run_id or legacy operation_id. Omit both for active task or IDLE. No history.")
async def status(run_id: str = "", operation_id: str = "") -> dict:
    if component is None:
        raise RuntimeError("Provider must be initialized")
    operation = await asyncio.to_thread(component.status, operation_key(run_id, operation_id))
    return operation_fields(operation)


@app.tool(description="Request task cancellation by run_id or legacy operation_id. Cancellation is confirmed by terminal status; already-issued jaw actions may finish.")
async def cancel(run_id: str = "", operation_id: str = "") -> dict:
    if component is None:
        raise RuntimeError("Provider must be initialized")
    operation = await asyncio.to_thread(component.cancel, operation_key(run_id, operation_id))
    return operation_fields(operation)

if __name__ == "__main__":
    provider.run()
