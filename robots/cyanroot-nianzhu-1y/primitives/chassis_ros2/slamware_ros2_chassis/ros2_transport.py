"""rclpy plumbing for ros2_backend.py: dict in, dict out.

Vendor traffic runs on this package's own node with a single-threaded
executor in a dedicated thread. Keeping the high-rate vendor callbacks off
the shared multi-threaded executor of robonix-api avoids its per-callback
overhead, which starved the provider's publishing threads.
"""
from __future__ import annotations

import importlib
import threading
from typing import Callable

import rclpy
from rclpy.executors import SingleThreadedExecutor
from robonix_api.ros import RosBackend, resolve_msg_type
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from . import ros2_fields
from .backend import BackendError


def _to_dict(msg) -> dict:
    return message_to_ordereddict(msg)


def _service_type(name: str):
    package, _, service = name.split("/")
    return getattr(importlib.import_module(f"{package}.srv"), service)


class RclpyTransport:
    def __init__(self) -> None:
        RosBackend.get().node                     # makes sure rclpy is initialised
        self._node = rclpy.create_node("slamware_vendor_link")
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._publishers: dict = {}
        self._clients: dict = {}
        self._subscriptions: list = []
        threading.Thread(target=self._spin, daemon=True, name="vendor-link-spin").start()

    def _spin(self) -> None:
        while rclpy.ok():
            self._executor.spin_once(timeout_sec=0.1)

    def subscribe(self, topic: str, msg_type: str, callback: Callable[[dict], None]) -> None:
        extract = ros2_fields.BY_TYPE.get(msg_type, _to_dict)
        handler = lambda msg: callback(extract(msg))  # noqa: E731
        self._subscriptions.append(self._node.create_subscription(
            resolve_msg_type(msg_type), topic, handler, RosBackend.qos("best_effort")))

    def publish(self, topic: str, msg_type: str, fields: dict) -> None:
        if topic not in self._publishers:
            self._publishers[topic] = self._node.create_publisher(
                resolve_msg_type(msg_type), topic, RosBackend.qos("reliable"))
        msg = resolve_msg_type(msg_type)()
        set_message_fields(msg, fields)
        self._publishers[topic].publish(msg)

    def call(self, service: str, srv_type: str, fields: dict, timeout: float) -> dict:
        cls = _service_type(srv_type)
        if service not in self._clients:
            self._clients[service] = self._node.create_client(cls, service)
        client = self._clients[service]
        if not client.wait_for_service(timeout_sec=timeout):
            raise BackendError(f"service {service} not available")
        request = cls.Request()
        set_message_fields(request, fields)
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            future.cancel()
            raise BackendError(f"service {service} timed out")
        if future.exception() is not None:
            raise BackendError(f"service {service} failed: {future.exception()}")
        return _to_dict(future.result())
