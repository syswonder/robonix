"""Robonix provider entry point: ``python -m slamware_ros2_chassis.provider``.

Binds the contract table (contracts.py) to robonix-api: lifecycle, gRPC
handlers, the MCP tool for ``move``, the twist_in subscription, topic output
and the periodic tick. All behaviour lives in ChassisCore.

Needs the packages installed by scripts/build.sh and, for topics, ROS 2.
"""
from __future__ import annotations

import importlib
import logging
import os
import threading
import time

from google.protobuf import json_format
from robonix_api import Err, Ok, Primitive

from . import contracts
from .clock import MonotonicClock
from .config import Config
from .core import ChassisCore

_log = logging.getLogger(__name__)
PROVIDER_ID = os.environ.get("SLAMWARE_CHASSIS_PROVIDER_ID", "slamware_ros2_chassis")
primitive = Primitive(id=PROVIDER_ID, namespace="robonix/primitive/chassis")


def _backend_factory(cfg: Config):
    if cfg.backend == "fake":
        from .fake_backend import FakeBackend
        return FakeBackend(MonotonicClock())
    module = importlib.import_module("slamware_ros2_chassis.ros2_backend")
    return module.Ros2Backend(cfg)


core = ChassisCore(_backend_factory, MonotonicClock())
_stop = threading.Event()
_threads: list[threading.Thread] = []


# -- message conversion ---------------------------------------------------------
def _pb2_class(idl: str, suffix: str):
    package, _, name = idl.split("/")
    module = importlib.import_module(f"{package}_pb2")
    return getattr(module, f"{name[:-len('.srv')]}_{suffix}")


def _to_dict(message) -> dict:
    return json_format.MessageToDict(message, preserving_proto_field_name=True,
                                     always_print_fields_with_no_presence=True)


def _reply(idl: str, fields: dict):
    return json_format.ParseDict(fields, _pb2_class(idl, "Response")(),
                                 ignore_unknown_fields=True)


def _bind_rpc(contract_id: str, spec: contracts.Rpc) -> None:
    def handler(request):
        return _reply(spec.idl, spec.call(core, _to_dict(request)))
    handler.__doc__ = contract_id
    primitive.provides_grpc(contract_id)(handler)


for _cid, _spec in contracts.RPC.items():
    _bind_rpc(_cid, _spec)


@primitive.provides_grpc(contracts.HEALTH_STREAM)
def health_stream(request):
    """Health state, one frame per health_period_sec."""
    period = core.cfg.health_period_sec if core.cfg else 1.0
    while not _stop.is_set():
        yield _reply(contracts.HEALTH_STREAM_IDL, {"state": core.health()})
        _stop.wait(period)


def _bind_move_mcp() -> None:
    try:
        types = importlib.import_module("chassis_mcp")
    except ImportError:
        return  # MCP types not generated: gRPC move stays available
    request_cls = types.ExecuteMoveCommand_Request
    response_cls = types.ExecuteMoveCommand_Response
    move_rpc = contracts.RPC["robonix/primitive/chassis/move"]

    def move(req):
        """Move the base once: forward_m (m, + forward), else rotate_deg (deg, + left),
        else a bounded velocity for duration_sec. Returns a JSON status."""
        return response_cls.from_dict(move_rpc.call(core, req.to_dict()))

    move.__annotations__ = {"req": request_cls, "return": response_cls}
    primitive.provides_mcp("robonix/primitive/chassis/move")(move)


_bind_move_mcp()


# -- lifecycle ------------------------------------------------------------------
def _result(reply: dict):
    return Ok() if reply["ok"] else Err(reply["error"])


@primitive.on_init
def on_init(cfg: dict):
    reply = core.init(cfg or {})
    if reply["ok"]:
        _start_io()
    return _result(reply)


@primitive.on_activate
def on_activate():
    return _result(core.activate())


@primitive.on_deactivate
def on_deactivate():
    return _result(core.deactivate())


@primitive.on_shutdown
def on_shutdown():
    _stop.set()
    return _result(core.shutdown())


def _fill(msg, fields: dict) -> None:
    """Set message fields from a dict whose values already have the field types
    (lighter than the generic, type-checking set_message_fields)."""
    for key, value in fields.items():
        if isinstance(value, dict):
            _fill(getattr(msg, key), value)
        else:
            setattr(msg, key, value)


def _start_io() -> None:
    cfg = core.cfg
    publishers = {}
    for cid, topic in contracts.TOPICS_OUT.items():
        publishers[cid] = primitive.create_publisher(
            cid, topic=f"{cfg.topic_prefix}/{topic.suffix}", msg_type=topic.msg_type,
            qos="reliable" if topic.suffix == "map" else "best_effort")

    def on_twist(msg) -> None:
        core.twist(msg.linear.x, msg.angular.z)

    primitive.create_subscription(contracts.TWIST_IN, topic=f"{cfg.topic_prefix}/cmd_vel",
                                  msg_type="geometry_msgs/msg/Twist", callback=on_twist)

    def publish_loop() -> None:
        from robonix_api.ros import RosBackend, resolve_msg_type
        node = RosBackend.get().node
        due = {cid: 0.0 for cid in contracts.TOPICS_OUT}
        failed: set = set()
        tick = time.monotonic()
        # Fixed-rate schedule: the period includes the publishing work itself.
        while not _stop.wait(max(0.0, tick + cfg.publish_period_sec - time.monotonic())):
            tick = max(tick + cfg.publish_period_sec, time.monotonic() - cfg.publish_period_sec)
            stamp = node.get_clock().now().to_msg()
            now = time.monotonic()
            for cid, topic in contracts.TOPICS_OUT.items():
                # Half a loop period of slack: a topic due every loop must not
                # be skipped because this wake-up came a few microseconds early.
                if now < due[cid] - cfg.publish_period_sec / 2:
                    continue
                due[cid] = now + getattr(cfg, topic.period_key)
                try:
                    fields = topic.read(core)
                    if fields is None:
                        continue
                    msg = resolve_msg_type(topic.msg_type)()
                    _fill(msg, fields)
                    msg.header.stamp = stamp
                    publishers[cid].publish(msg)
                except Exception:  # noqa: BLE001 -- one bad topic must not stop the others
                    if cid not in failed:
                        failed.add(cid)
                        _log.exception("publishing %s failed; other topics continue", cid)

    def tick_loop() -> None:
        while not _stop.wait(cfg.control_period_sec):
            core.tick()

    for target in (publish_loop, tick_loop):
        thread = threading.Thread(target=target, daemon=True, name=target.__name__)
        thread.start()
        _threads.append(thread)


if __name__ == "__main__":
    primitive.run()
