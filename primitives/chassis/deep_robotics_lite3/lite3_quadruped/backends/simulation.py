"""MuJoCo/ROS 2 backend with no physical-robot network operations."""

from __future__ import annotations

import logging
import subprocess
import threading
import time

from .base import Backend, RequiredTopic

log = logging.getLogger("lite3.simulation")

POSTURE_SERVICES = {
    "stand": "/lite3_sim/stand",
    "sit": "/lite3_sim/lie_down",
    "lie_down": "/lite3_sim/lie_down",
    "zero": "/lite3_sim/reset",
    "reset": "/lite3_sim/reset",
    "init": "/lite3_sim/reset",
    "emergency_stop": "/lite3_sim/emergency_stop",
}


class SimulationBackend(Backend):
    name = "simulation"
    active = False

    def prepare(self) -> None:
        log.info("simulation backend uses external Lite3 MuJoCo Bridge")

    def required_topics(self) -> tuple[RequiredTopic, ...]:
        return (
            RequiredTopic("/clock", "rosgraph_msgs/msg/Clock"),
            RequiredTopic(self.config.odom_topic, "nav_msgs/msg/Odometry"),
            RequiredTopic("/joint_states", "sensor_msgs/msg/JointState"),
        )

    def wait_ready(self):
        return all(self.wait_for_topic(topic) for topic in self.required_topics())

    def wait_for_topic(self, topic: RequiredTopic) -> bool:
        """Use a ROS graph query to avoid Fast DDS short-lived subscription races."""
        deadline = time.monotonic() + self.config.sentinel_timeout_s
        while time.monotonic() < deadline:
            remaining = max(0.1, deadline - time.monotonic())
            try:
                result = subprocess.run(
                    ["ros2", "topic", "type", topic.name],
                    capture_output=True,
                    text=True,
                    timeout=min(5.0, remaining),
                    check=False,
                )
            except subprocess.TimeoutExpired:
                continue
            if result.returncode == 0 and result.stdout.strip() == topic.msg_type:
                log.info("discovered topic: %s [%s]", topic.name, topic.msg_type)
                return True
            time.sleep(min(0.2, remaining))
        return False

    def verify_activity(self) -> None:
        for topic in self.required_topics():
            try:
                result = subprocess.run(
                    ["ros2", "topic", "echo", "--once", topic.name, topic.msg_type],
                    capture_output=True,
                    text=True,
                    timeout=self.config.sentinel_timeout_s,
                    check=False,
                )
            except subprocess.TimeoutExpired as error:
                raise RuntimeError(
                    f"topic {topic.name} exists but did not publish in time"
                ) from error
            if result.returncode != 0:
                detail = (result.stderr or result.stdout).strip()
                raise RuntimeError(
                    f"topic {topic.name} exists but is not updating: {detail}"
                )
            log.info("active topic verified: %s", topic.name)

    def activate(self) -> None:
        self.active = True

    def set_posture(self, posture: str) -> tuple[bool, str]:
        service = POSTURE_SERVICES.get(posture)
        if service is None:
            return False, (
                f"unknown simulation posture '{posture}'; "
                f"valid={sorted(POSTURE_SERVICES)}"
            )
        return self._trigger(service)

    def _trigger(self, service):
        from robonix_api.ros import RosBackend
        from std_srvs.srv import Trigger

        ros = RosBackend.get()
        client = ros.create_client(Trigger, service)
        try:
            if not client.wait_for_service(timeout_sec=1.0):
                return False, f"simulation service unavailable: {service}"
            done = threading.Event()
            future = client.call_async(Trigger.Request())
            future.add_done_callback(lambda _: done.set())
            if not done.wait(timeout=2.0):
                future.cancel()
                return False, f"simulation service timed out: {service}"
            result = future.result()
            return result.success, result.message
        finally:
            ros.node.destroy_client(client)

    def shutdown(self) -> None:
        if self.active:
            self.active = False
            success, message = self.set_posture("emergency_stop")
            if not success:
                raise RuntimeError(message)
