# SPDX-License-Identifier: Apache-2.0
import hashlib
import json
import math
import os
import re
import signal
import subprocess
import threading
import time
from collections import deque

from robonix_api.ros import RosBackend


def stamp_ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def fingerprint(serial, info, fmt):
    k = [round(float(v), 6) for v in info.k]
    payload = {
        "serial": serial,
        "width": info.width,
        "height": info.height,
        "format": fmt,
        "processing": "undistorted-sameK-v1",
        "k": [k[:3], k[3:6], k[6:]],
        "d": [round(float(v), 6) for v in info.d],
    }
    return hashlib.sha256(
        json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()


def stop_group(proc):
    # ros2 launch may exit before its component container.
    for sig, seconds in ((signal.SIGTERM, 5), (signal.SIGKILL, 2)):
        try:
            os.killpg(proc.pid, sig)
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                proc.poll()
                os.killpg(proc.pid, 0)
                time.sleep(0.05)
        except ProcessLookupError:
            proc.wait(timeout=1)
            return
    raise RuntimeError("Orbbec process group still alive, refusing duplicate launch")


class Stream:
    """One launch owns its subscriptions so late callbacks cannot populate a new cache."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.backend = RosBackend.get()
        self.lock = threading.Lock()
        self.frames = {}
        self.history = {kind: deque(maxlen=5) for kind in ("rgb", "depth")}
        self.diagnostic = "no driver errors recognized"
        self.last_transform = None
        self.subs = []
        self.pubs = {}
        self.proc = self.listener = self.identity = self.serial = None
        self.key = ""
        self.ready = False

    def start(self, args):
        from geometry_msgs.msg import TransformStamped
        from sensor_msgs.msg import CameraInfo, Image
        from tf2_ros import Buffer, TransformListener

        self.proc = subprocess.Popen(
            args,
            start_new_session=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            errors="replace",
        )
        threading.Thread(target=self.read_identity, daemon=True).start()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.backend.node)
        for kind, cls in (("intrinsics", CameraInfo), ("extrinsics", TransformStamped)):
            self.pubs[kind] = self.backend.create_publisher(
                cls, self.cfg[kind + "_topic"], qos="latched"
            )
        for kind in ("rgb", "camera_info", "depth"):
            if kind == "depth" and not self.cfg["enable_depth"]:
                continue
            cls = CameraInfo if kind == "camera_info" else Image
            self.subs.append(
                self.backend.create_subscription(
                    cls,
                    self.cfg[kind + "_topic"],
                    lambda msg, k=kind: self.receive(k, msg),
                    qos="best_effort",
                )
            )

    def read_identity(self):
        # Drain stdout without retaining logs or exposing device identifiers.
        with self.proc.stdout as output:
            for line in output:
                for reason in (
                    "not found",
                    "Permission denied",
                    "uvc_open",
                    "Failed to start pipeline",
                    "Resource busy",
                    "No device",
                ):
                    if reason in line:
                        self.diagnostic = reason
                serial = re.search(r"Serial number:\s*(\S+)", line)
                legacy = re.search(
                    r"stream color is enabled - width: (\d+), height: (\d+), fps: \d+, Format: (\w+)",
                    line,
                )
                mode = legacy or re.search(
                    r"\bcolor Frame - Width: (\d+) Height: (\d+) fps: \d+ Format: (\w+)",
                    line,
                )
                with self.lock:
                    if serial:
                        if self.serial and self.serial != serial[1]:
                            self.ready = False
                        self.serial = serial[1]
                    if mode:
                        fmt = mode[3]
                        # Keep the 1.5.12 enum spelling used in saved calibration keys.
                        if not legacy and not fmt.startswith("OB_FORMAT_"):
                            fmt = "OB_FORMAT_" + fmt
                        selected = (int(mode[1]), int(mode[2]), fmt)
                        if self.identity and self.identity != selected:
                            self.ready = False
                        self.identity = selected

    def receive(self, kind, msg):
        with self.lock:
            self.frames[kind] = (msg, time.monotonic())
            if kind in self.history:
                self.history[kind].append(self.frames[kind])
            if kind == "camera_info" and self.ready:
                if self.geometry(msg) != self.calibration:
                    self.ready = False
                else:
                    self.pubs["intrinsics"].publish(msg)

    @staticmethod
    def geometry(info):
        return (
            info.width,
            info.height,
            info.header.frame_id,
            info.distortion_model,
            tuple(info.k),
            tuple(info.d),
        )

    def check_ready(self):
        with self.lock:
            if len(self.frames) < 2 + self.cfg["enable_depth"]:
                return False
            rgb = self.frames["rgb"][0]
            info = self.frames["camera_info"][0]
            if (rgb.width, rgb.height, rgb.header.frame_id) != (
                info.width,
                info.height,
                info.header.frame_id,
            ) or info.header.frame_id != self.cfg["cam_frame"]:
                raise ValueError("color geometry or optical frame mismatch")
            if (
                len(info.k) != 9
                or info.k[0] <= 0
                or info.k[4] <= 0
                or not all(map(math.isfinite, [*info.k, *info.d]))
            ):
                raise ValueError("invalid CameraInfo")
            if self.cfg["enable_depth"] and self.frames["depth"][0].encoding != "16UC1":
                raise ValueError("expected 16UC1 depth")
            if not self.serial or not self.identity:
                self.diagnostic = "waiting for serial and color mode in INFO logs"
                return False
            if (
                self.cfg["serial_number"]
                and self.cfg["serial_number"].lower() != self.serial.lower()
            ):
                raise ValueError("wrong camera serial")
            expected = self.cfg["expected_camera_key"]
            w, h, fmt = self.identity
            if (w, h) != (info.width, info.height):
                raise ValueError("selected stream differs from CameraInfo")
            self.key = fingerprint(self.serial, info, fmt)
            if expected and expected != self.key:
                raise ValueError(f"camera_key mismatch, actual {self.key}")
            self.calibration = self.geometry(info)
            self.pubs["intrinsics"].publish(info)
            self.ready = True
            return True

    def publish_transform(self):
        from rclpy.time import Time
        from tf2_ros import TransformException

        try:
            transform = self.tf.lookup_transform(
                self.cfg["base_frame"], self.cfg["cam_frame"], Time()
            )
        except TransformException:
            return False
        if transform.transform != self.last_transform:
            self.pubs["extrinsics"].publish(transform)
            self.last_transform = transform.transform
        return True

    def stalled(self):
        with self.lock:
            return not self.ready or any(
                time.monotonic() - at > self.cfg["stall_restart_s"]
                for _, at in self.frames.values()
            )

    def sample(self, kind, paired=False):
        with self.lock:
            if (
                not self.ready
                or self.proc.poll() is not None
                or kind not in self.frames
            ):
                raise RuntimeError(f"{kind} unavailable")
            msg, at = self.frames[kind]
            if time.monotonic() - at > 1:
                raise RuntimeError("stale image")
            info = self.frames["camera_info"][0]
            if (
                kind == "rgb"
                and (msg.width, msg.height, msg.header.frame_id) != self.calibration[:3]
            ):
                raise ValueError("RGB geometry changed")
            if not paired:
                return msg, info, None, 0
            if not self.cfg["depth_registration"] or not self.history["depth"]:
                raise RuntimeError("registered depth unavailable")
            for rgb, at in reversed(self.history["rgb"]):
                depth, received = min(
                    self.history["depth"],
                    key=lambda pair: abs(stamp_ns(pair[0]) - stamp_ns(rgb)),
                )
                skew = abs(stamp_ns(depth) - stamp_ns(rgb)) / 1e9
                if (
                    time.monotonic() - min(at, received) > 1
                    or skew > self.cfg["max_depth_skew_s"]
                ):
                    continue
                for image in (rgb, depth):
                    if (
                        image.width,
                        image.height,
                        image.header.frame_id,
                    ) != self.calibration[:3]:
                        raise ValueError("registered geometry mismatch")
                return rgb, info, depth, skew
            raise ValueError("no synchronized depth")

    def close(self):
        with self.lock:
            self.ready = False
            self.frames.clear()
            for history in self.history.values():
                history.clear()
        if self.proc:
            stop_group(self.proc)
            self.proc = None
        if self.listener:
            self.listener.unregister()
            self.listener = None
        while self.subs:
            self.backend.node.destroy_subscription(self.subs.pop())
        while self.pubs:
            self.backend.node.destroy_publisher(self.pubs.popitem()[1])
