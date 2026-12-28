"""Physical Lite3 motion-host backend."""

from __future__ import annotations

import logging
import socket
import struct
import threading
import time

from ..config import RuntimeConfig
from .base import Backend
from .protocol import State, decode, velocity_packets

log = logging.getLogger("lite3.hardware")

COMMANDS = {
    "stand": (0x21010202, 0, 0),
    "sit": (0x21010202, 0, 0),
    "zero": (0x21010C05, 0, 0),
    "init": (0x21010C03, 0, 0),
    "remote": (0x21010C02, 0, 1),
}
POSTURE_FRESHNESS = 0.25
STAND_BLOCKED_BASIC_STATES = {4, 5, 6, 7, 8, 9, 11, 16, 17, 18, 20, 99}
HEARTBEAT = (0x21040001, 0, 0)


class HardwareBackend(Backend):
    name = "hardware"

    def __init__(self, config: RuntimeConfig):
        super().__init__(config)
        raw = config.raw
        self.target_ip = raw.get("target_ip")
        self.target_port = raw.get("target_port", 43893)
        self.local_port = raw.get("local_port", 43897)
        self.timeout = raw.get("cmd_timeout_s", 0.5)
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.receiver = None
        self.worker = None
        self.heartbeat = None
        self.lock = threading.Lock()
        self.closing = False
        self.state_frame_bytes = raw.get("state_frame_bytes", 212)
        self.state: State | None = None
        self.last_state = float("-inf")
        self.last_velocity = None

    def prepare(self):
        if not self.target_ip:
            raise ValueError("hardware requires an explicit target_ip")
        self.receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.receiver.settimeout(0.1)
        self.receiver.bind((self.config.raw.get("local_ip", ""), self.local_port))
        self.worker = threading.Thread(target=self._receive, daemon=True)
        self.worker.start()

    def _receive(self):
        while not self.stop.is_set():
            try:
                packet, source = self.receiver.recvfrom(65535)
            except TimeoutError:
                continue
            if source[0] != self.target_ip:
                continue
            frame = decode(packet, self.state_frame_bytes)
            if frame is None:
                continue
            if isinstance(frame, State):
                self._record_state(frame)
            self.feedback.publish(frame)

    def _record_state(self, frame):
        with self.lock:
            self.state = frame
            self.last_state = time.monotonic()
            self.ready.set()

    def wait_ready(self):
        # A different ROS publisher must not unlock hardware initialization.
        return self.ready.wait(self.config.sentinel_timeout_s)

    def verify_activity(self):
        if not self.worker or not self.worker.is_alive():
            raise RuntimeError("motion receiver unavailable")
        if time.monotonic() - self.last_state > 1.0:
            raise RuntimeError("motion host feedback stale")

    def activate(self):
        self.verify_activity()
        # Starting a thread does not order its first send before initialization.
        self._send_udp(HEARTBEAT)
        self.heartbeat = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self.heartbeat.start()
        log.info("First heartbeat sent, requesting navigation mode")
        self._send_udp(COMMANDS["init"])
        time.sleep(2.0)
        self.verify_activity()

    def set_posture(self, posture):
        if posture not in COMMANDS:
            return False, f"unknown hardware posture '{posture}'"
        self.verify_activity()
        with self.lock:
            if self.closing:
                return False, "hardware shutting down"
            if posture in ("stand", "sit"):
                state = self.state
                if state is None or time.monotonic() - self.last_state >= POSTURE_FRESHNESS:
                    return False, "posture feedback unavailable"
                if self.last_velocity is not None or state.motion or state.error_state:
                    return False, "motion active or hardware fault"
                if state.posture == posture:
                    return True, f"already in posture '{posture}'"
                if posture == "sit" and state.posture != "stand":
                    return False, "sit requires stationary standing"
                # Transitions and recovery can report motion=0. Another toggle
                # could reverse the action or trigger recovery instead of standing.
                if posture == "stand" and state.basic in STAND_BLOCKED_BASIC_STATES:
                    return False, f"posture unavailable: basic={state.basic}"
            self._send_udp(COMMANDS[posture])
        time.sleep(1.0)
        return True, f"hardware posture '{posture}' dispatched"

    def confirm_posture(self, target):
        """Require fresh stationary reports across a settling interval."""
        deadline = time.monotonic() + 15.0
        since = None
        while time.monotonic() < deadline:
            with self.lock:
                now = time.monotonic()
                state = self.state
                if self.closing or state is None or now - self.last_state >= POSTURE_FRESHNESS:
                    return False, "Posture unconfirmed: feedback unavailable. Do not retry."
                if state.error_state:
                    return False, "Posture unconfirmed: hardware fault. Do not retry."
                if state.posture == target:
                    if since is None:
                        since = self.last_state
                    if self.last_state - since >= 0.5:
                        return True, f"Confirmed stationary posture: {target}"
                else:
                    since = None
            if self.stop.wait(0.05):
                break
        return False, "Posture unconfirmed. Check the robot before any further request."

    def interrupt_posture(self):
        with self.lock:
            self.closing = True

    def _send_udp(self, command):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.sendto(
                struct.pack("<III", *command), (self.target_ip, self.target_port)
            )

    def publish(self, twist):
        values = twist.linear.x, twist.linear.y, twist.angular.z
        with self.lock:
            if any(values):
                self.verify_activity()
                if not self._motion_allowed(time.monotonic()):
                    raise RuntimeError("Lite3 posture does not allow motion")
            self._velocity(*values)

    def _motion_allowed(self, now):
        return (
            not self.closing
            and now - self.last_state <= POSTURE_FRESHNESS
            and self.state is not None
            and self.state.can_move
        )

    def _velocity(self, x, y, yaw):
        packets = velocity_packets(x, y, yaw)
        if any((x, y, yaw)):
            self.last_velocity = time.monotonic()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for packet in packets:
                sock.sendto(packet, (self.target_ip, self.target_port))
        if not any((x, y, yaw)):
            self.last_velocity = None

    def _expire(self, now):
        with self.lock:
            if self.last_velocity is not None and (
                now - self.last_velocity >= self.timeout
                or not self._motion_allowed(now)
            ):
                self._velocity(0.0, 0.0, 0.0)

    def _heartbeat_loop(self):
        next_beat = time.monotonic() + 0.2
        while not self.stop.is_set():
            now = time.monotonic()
            try:
                self._expire(now)
                if now >= next_beat:
                    next_beat = now + 0.2
                    self._send_udp(HEARTBEAT)
            except OSError as error:
                log.warning("motion host send failed: %s", error)
            self.stop.wait(0.05)

    def shutdown(self):
        self.interrupt_posture()
        self.stop.set()
        for thread in (self.heartbeat, self.worker):
            if thread and thread.is_alive():
                thread.join(timeout=1.0)
        if self.receiver is not None:
            self.receiver.close()
        if any(
            thread and thread.is_alive() for thread in (self.worker, self.heartbeat)
        ):
            raise RuntimeError("hardware thread failed to exit")
