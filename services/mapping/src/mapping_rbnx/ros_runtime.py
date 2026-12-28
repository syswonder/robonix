# SPDX-License-Identifier: MulanPSL-2.0
"""Owned ROS entities: never destroy an entity under a spinning executor."""
from __future__ import annotations

import logging
import threading
import time

log = logging.getLogger(__name__)


class ObservationWorker:
    """A temporary receiver whose entity set is fixed before dispatch starts."""

    def __init__(self, source_node, setup, teardown=None):
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        self.node = Node(f"mapping_observation_{time.monotonic_ns()}", context=source_node.context)
        self.executor = SingleThreadedExecutor(context=source_node.context)
        self.stop = threading.Event()
        self.error = None
        self.thread = None
        self.teardown = teardown
        self.closed = False
        try:
            setup(self.node)
            self.executor.add_node(self.node)
            self.thread = threading.Thread(target=self._spin, name="mapping-observation", daemon=True)
            self.thread.start()
        except Exception:
            self.close()
            raise

    def _spin(self):
        try:
            while not self.stop.is_set():
                self.executor.spin_once(timeout_sec=.05)
        except Exception as exc:
            self.error = exc
            log.exception("temporary mapping observation executor failed")

    def check(self):
        if self.error is not None:
            raise RuntimeError(f"mapping observation executor failed: {self.error}") from self.error
        if self.thread is not None and not self.thread.is_alive() and not self.stop.is_set():
            raise RuntimeError("mapping observation executor stopped unexpectedly")

    def close(self):
        if self.closed:
            return
        self.stop.set()
        self.executor.wake()
        if self.thread is not None:
            self.thread.join(timeout=5.)
            if self.thread.is_alive():
                # Do not destroy entities that are still in use.
                raise RuntimeError("mapping observation executor did not stop; entities retained")
        self.executor.shutdown()
        try:
            if self.teardown is not None:
                self.teardown()
        finally:
            self.node.destroy_node()
            self.closed = True


def call_service(source_node, srv_type, name, request, timeout_s):
    """Spin a private client in the caller, independent of shared subscriptions.

    No background thread owns this executor; finally runs only after dispatch
    has returned. Preserve discovery/response timeouts and never retry writes.
    """
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    node = executor = future = None
    try:
        node = Node(f"mapping_service_{time.monotonic_ns()}", context=source_node.context)
        executor = SingleThreadedExecutor(context=source_node.context)
        client = node.create_client(srv_type, name)
        executor.add_node(node)
        if not client.wait_for_service(timeout_sec=min(timeout_s, 10.)):
            return False, f"service {name} unavailable"
        future = client.call_async(request)
        executor.spin_until_future_complete(future, timeout_sec=timeout_s)
        if not future.done():
            future.cancel()
            return False, f"service {name} timed out after {timeout_s:.0f}s"
        return True, future.result()
    except Exception as exc:
        return False, f"service {name} raised {exc}"
    finally:
        if future is not None and not future.done():
            future.cancel()
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
