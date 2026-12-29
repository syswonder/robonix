"""Atlas RPC binding for manipulation. Contract IDs are fixed; instance IDs are configured."""

from __future__ import annotations

import asyncio
from datetime import timedelta
import json
import threading
import time
from pathlib import Path

from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client
from robonix_api import ATLAS
import yaml


PREFIX = {
    "gripper": "robonix/primitive/gripper",
    "hand": "robonix/primitive/hand",
    "detector": "robonix/service/perception/object_detect",
    "planner": "robonix/service/perception/grasp_pose",
    "motion": "robonix/service/manipulation",
}


def dumps(data):
    return json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(",", ":"))


def load_yaml(path):
    with Path(path).open() as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"Expected a mapping in {path}")
    return data


class AtlasClient:
    def __init__(self, provider, bindings):
        self.provider = provider
        self.bindings = bindings
        self.hand_stream = None
        self.topic_lock = threading.Lock()
        self.topic_streams = {}

    def topic_snapshot(self, group, method, message_type):
        key = (group, method)
        if key not in self.topic_streams:
            with self.topic_lock:
                if key not in self.topic_streams:
                    from rosidl_runtime_py.convert import message_to_ordereddict

                    contract = f"{PREFIX[group]}/{method}"
                    cap = ATLAS.find_unique_capability(
                        contract_id=contract,
                        provider_id=self.bindings[group],
                        transport="ros2",
                    )
                    edge = self.provider.connect_capability(cap, contract, "ros2")
                    cache = {"message": None, "stamp": 0.0}

                    def on_message(message):
                        cache.update(
                            message=message_to_ordereddict(message),
                            stamp=time.monotonic(),
                        )

                    try:
                        sub = self.provider.create_subscription(
                            contract,
                            topic=edge.endpoint,
                            msg_type=message_type,
                            callback=on_message,
                            qos="best_effort",
                            declare=False,
                        )
                    except Exception:
                        edge.close()
                        raise
                    self.topic_streams[key] = (cache, edge, sub)
        cache = self.topic_streams[key][0]
        deadline = time.monotonic() + 2
        while cache["message"] is None and time.monotonic() < deadline:
            time.sleep(0.02)
        if cache["message"] is None or time.monotonic() - cache["stamp"] > 2:
            raise ValueError("STALE_FEEDBACK: standard device topic is stale")
        return cache["message"]

    def gripper_state(self):
        import grpc
        from google.protobuf.json_format import MessageToDict
        from gripper_pb2 import GetGripperState_Request, GetGripperState_Response

        contract = PREFIX["gripper"] + "/get_state"
        target = self.bindings["gripper"]
        ATLAS.find_unique_capability(contract_id=contract, provider_id=target, transport="grpc")
        edge = ATLAS.connect_capability(consumer_id=self.provider.id, provider_id=target,
                                        contract_id=contract, transport="grpc")
        try:
            with grpc.insecure_channel(edge.endpoint) as channel:
                rpc = channel.unary_unary("/robonix.contracts.RobonixPrimitiveGripperGetState/GetGripperState",
                    request_serializer=GetGripperState_Request.SerializeToString,
                    response_deserializer=GetGripperState_Response.FromString)
                result = rpc(GetGripperState_Request(), timeout=3)
                if not result.ok:
                    raise ValueError(result.message)
                return MessageToDict(result, preserving_proto_field_name=True,
                                     always_print_fields_with_no_presence=True)
        finally:
            edge.close()

    def hand_state(self):
        """Read the existing standard ROS hand stream without redefining it as RPC."""
        if self.hand_stream is None:
            with self.topic_lock:
                if self.hand_stream is None:
                    contract = f"{PREFIX['hand']}/state_joint"
                    cap = ATLAS.find_unique_capability(
                        contract_id=contract,
                        provider_id=self.bindings["hand"],
                        transport="ros2",
                    )
                    edge = self.provider.connect_capability(cap, contract, "ros2")
                    cache = {"stamp": 0.0, "joints": [], "moving": True}

                    def on_state(message):
                        now = time.time()
                        measured = [
                            {"name": item.name, "value": float(item.value)}
                            for item in message.joints
                        ]
                        previous = {
                            item["name"]: item["value"] for item in cache["joints"]
                        }
                        dt = now - cache["stamp"]
                        moving = (
                            not previous
                            or dt <= 0
                            or any(
                                abs(item["value"] - previous.get(item["name"], 10)) / dt
                                > 0.03
                                for item in measured
                            )
                        )
                        cache.update(stamp=now, joints=measured, moving=moving)

                    try:
                        sub = self.provider.create_subscription(
                            contract,
                            topic=edge.endpoint,
                            msg_type="hand/msg/JointState",
                            callback=on_state,
                            qos="best_effort",
                            declare=False,
                        )
                    except Exception:
                        edge.close()
                        raise
                    self.hand_stream = (cache, edge, sub)
        cache = self.hand_stream[0]
        deadline = time.monotonic() + 2
        while not cache["stamp"] and time.monotonic() < deadline:
            time.sleep(0.02)
        return {
            "joints": list(cache["joints"]),
            "moving": cache["moving"],
            "faults": [],
            "sampled_at_unix_s": cache["stamp"],
        }

    def close(self):
        for _, edge, _ in self.topic_streams.values():
            edge.close()
        self.topic_streams.clear()
        if self.hand_stream:
            self.hand_stream[1].close()
            self.hand_stream = None

    async def _call(self, group, method, arguments):
        method = {("detector", "detect"): "detect_object", ("planner", "plan"): "grasp_request"}.get((group, method), method)
        target = self.bindings[group]
        contract = f"{PREFIX[group]}/{method}"
        cap = ATLAS.find_unique_capability(
            contract_id=contract, provider_id=target, transport="mcp"
        )
        # This call owns the edge lifetime. Avoid retaining closed edges in the provider.
        edge = ATLAS.connect_capability(
            consumer_id=self.provider.id,
            provider_id=cap.provider_id,
            contract_id=contract,
            transport="mcp",
        )
        try:
            timeout = timedelta(seconds=75)
            async with streamablehttp_client(
                edge.endpoint, timeout=timeout, sse_read_timeout=timeout
            ) as (read, write, _):
                async with ClientSession(
                    read, write, read_timeout_seconds=timeout
                ) as session:
                    await session.initialize()
                    reply = await session.call_tool(method, arguments)
            if reply.isError:
                raise RuntimeError(f"{contract}: MCP transport or handler error")
            response = reply.structuredContent
            if response is None:
                response = json.loads(
                    "".join(
                        item.text for item in reply.content if hasattr(item, "text")
                    )
                )
            elif (
                isinstance(response, dict)
                and response.keys() == {"result"}
                and isinstance(response["result"], dict)
            ):
                # FastMCP wraps structured replies as {"result": ...}.
                response = response["result"]
            if not response["ok"]:
                # Preserve machine-readable semantic codes across service hops.
                code = response.get("error_code", "")
                message = response["message"]
                raise ValueError(message if not code or message.startswith(code) else f"{code}: {message}")
            return (
                json.loads(response["result_json"])
                if "result_json" in response
                else response
            )
        finally:
            edge.close()

    def call(self, group, method, **arguments):
        return asyncio.run(self._call(group, method, arguments))

    def exchange(self, group, method, payload):
        return self.call(group, method, **payload)


async def respond(response_type, fn, *args):
    try:
        result = await asyncio.to_thread(fn, *args)
        return response_type(ok=True, message="", result_json=dumps(result))
    except Exception as exc:
        return response_type(ok=False, message=str(exc), result_json="{}")
