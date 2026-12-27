"""Localization worker consuming only ROS primitive contracts; no device I/O."""

import argparse
from collections import deque
import json
import math
import uuid
import numpy as np
from pathlib import Path
import signal
import threading
import time
import queue

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import (
    TransformStamped,
    PoseWithCovarianceStamped,
    TwistStamped,
    Vector3Stamped,
)
from nav_msgs.msg import Odometry
from gnss.msg import GnssStatus
from sensor_msgs.msg import NavSatFix, Imu
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from .configuration import validate
from .inputs import Inputs
from .fusion import FusionFeedback
from .eskf import InertialContinuityError
from .geometry import wrap, matrix_quaternion


def tf_key(t):
    p, q = t.transform.translation, t.transform.rotation
    return (
        t.header.frame_id,
        t.child_frame_id,
        t.header.stamp.sec,
        t.header.stamp.nanosec,
        p.x,
        p.y,
        p.z,
        q.x,
        q.y,
        q.z,
        q.w,
    )


class Localizer(Node):
    def __init__(self, config):
        super().__init__("outdoor_localization")
        self.config = config
        self.inputs = Inputs(config)
        self.active = False
        self.last_publish = -math.inf
        self.navigation_epoch = uuid.uuid4().hex
        self.sent = deque(maxlen=300)
        self.conflict = False
        out = config["output_topics"]
        self.odom = self.create_publisher(Odometry, out["odom"], 10)
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, out["pose"], 10
        )
        self.status_pub = self.create_publisher(String, out["status"], 10)
        self.tf_pub = self.create_publisher(TFMessage, out["tf"], 50)
        self.imu_tf_frame = None
        self.imu_tf_pub = (self.create_publisher(
            TFMessage, out["tf_static"], QoSProfile(depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)) if config["publish_imu_tf"] else None)
        self.create_subscription(TFMessage, out["tf"], self.on_tf, 100)
        types = {
            "gnss_fix": NavSatFix,
            "gnss_velocity": TwistStamped,
            "rtk_status": GnssStatus,
            "imu": Imu,
            "gyro": Vector3Stamped,
            "imu_status": String,
            **({"inertial": Imu} if config["estimator_mode"] == "eskf" else {}),
        }
        for role, typ in types.items():
            self.create_subscription(
                typ,
                config["topic_remap"][role],
                lambda m, r=role: self.receive(r, m),
                QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT) if role == "inertial" else qos_profile_sensor_data,
            )
        self.heading_requests = queue.Queue()
        self.create_timer(0.02, self.tick)
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

        owner = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path != "/status":
                    self.send_error(404)
                    return
                data = json.dumps(owner.snapshot(), allow_nan=False).encode()
                self.send_response(200)
                self.end_headers()
                self.wfile.write(data)

            def do_POST(self):
                if self.path == '/heading-calibration':
                    try:
                        size = int(self.headers.get('Content-Length', '0'))
                        if not 0 < size <= 65536:
                            raise ValueError('Invalid request size')
                        item = dict(payload=json.loads(self.rfile.read(size)), event=threading.Event())
                        owner.heading_requests.put(item)
                        if not item['event'].wait(3):
                            item['canceled'] = True
                            raise ValueError('Heading save timed out; check the localization service')
                        if item.get('error'):
                            raise ValueError(item['error'])
                        data = json.dumps(item['result'], allow_nan=False).encode()
                        self.send_response(200)
                    except (ValueError, TypeError, KeyError) as error:
                        data = json.dumps({'ok':False, 'error':str(error)}).encode()
                        self.send_response(400)
                    self.send_header('Content-Type', 'application/json')
                    self.end_headers()
                    self.wfile.write(data)
                    return
                if self.path != "/active":
                    self.send_error(404)
                    return
                payload = json.loads(
                    self.rfile.read(int(self.headers.get("Content-Length", "0")))
                )
                if type(payload.get("active")) is not bool:
                    self.send_error(400)
                    return
                owner.active = payload["active"]
                self.send_response(200)
                self.end_headers()

            def log_message(self, *_):
                pass

        self.http = ThreadingHTTPServer(
            ("127.0.0.1", config.get("http_port", 19980)), Handler
        )
        threading.Thread(target=self.http.serve_forever, daemon=True).start()

    def receive(self, role, msg):
        if role in ("imu", "inertial") and self.imu_tf_pub is not None:
            frame = msg.header.frame_id
            if frame and frame != "base_link" and frame != self.imu_tf_frame:
                t = TransformStamped()
                t.header.stamp = self.get_clock().now().to_msg()
                t.header.frame_id, t.child_frame_id = "base_link", frame
                xyz = self.config["fusion"]["imu_xyz_m"]
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
                q = matrix_quaternion(self.config["imu"]["base_from_imu_rotation"])
                t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
                self.imu_tf_pub.publish(TFMessage(transforms=[t]))
                self.imu_tf_frame = frame
        if role == "imu_status":
            try:
                msg = json.loads(msg.data)
                if not isinstance(msg, dict):
                    raise ValueError("Expected object")
            except (ValueError, TypeError):
                self.inputs.values.pop(role, None)
                return
        self.inputs.put(
            role, msg, time.monotonic(), self.get_clock().now().nanoseconds / 1e9
        )

    def on_tf(self, msg):
        for t in msg.transforms:
            if t.child_frame_id in ("base_link", "odom") and tf_key(t) not in self.sent:
                self.conflict = True

    def transform(self, stamp, parent, child, x, y, yaw):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation.z = math.sin(yaw / 2)
        t.transform.rotation.w = math.cos(yaw / 2)
        self.sent.append(tf_key(t))
        return t

    def capture_block_reason(self, now, sample):
        config = self.config
        engine = self.inputs.engine
        if not self.active:
            return "localization_inactive"
        if self.conflict:
            return "localization_tf_conflict"
        if config["require_map_reference"] and not config.get("map_id"):
            return "map_reference_required"
        if engine.fault or engine.grade not in ("fixed", "float"):
            return engine.fault or self.inputs.reason or "rtk_fix_required"
        if not config["antenna_offset_confirmed"] or not config["imu"]["mounting_confirmed"]:
            return "localization_extrinsics_unconfirmed"
        if not engine.heading_ready(now):
            return "imu_heading_not_ready"
        if not sample:
            return "localization_pose_not_ready"
        return None

    def snapshot(self):
        now = time.monotonic()
        e = self.inputs.engine
        c = self.config
        bound = not c["require_map_reference"] or bool(c.get("map_id"))
        imu_stream = self.inputs.imu_diagnostics(now)
        imu_lost = (imu_stream.get("serial_connected") is False
                    or imu_stream.get("state") == "interrupted")
        ready = (bound and e.ready(now) and self.active and not self.conflict
                 and not imu_lost)
        sample = e.sample(now) if bound else None
        capture_block = self.capture_block_reason(now, sample)
        fused = isinstance(e, FusionFeedback)
        fusion = e.diagnostics(now) if fused else None
        rtk, at = self.inputs.values.get("rtk_status", (None, -math.inf))
        rtk_diagnostic = self.inputs.rtk_diagnostics(now)
        reported_speed_accuracy = (rtk is not None and rtk.velocity_stamp_valid
                                   and math.isfinite(rtk.speed_accuracy_mps) and rtk.speed_accuracy_mps > 0)
        if fusion is not None:
            age = now-at
            fresh = rtk is not None and 0 <= age < c["sensor_timeout_s"] and all(
                0 <= value and value + age < c["sensor_timeout_s"]
                for value in (rtk.fix_age_s, rtk.measurement_age_s))
            fusion["rtk_grade"] = (
                {"RTK_FIXED": "fixed", "RTK_FLOAT": "float"}.get(rtk_diagnostic["state"], "unavailable")
                if fresh else "unavailable"
            )
        return {
            "status_stamp_s": self.get_clock().now().nanoseconds/1e9,
            "estimator_mode": c["estimator_mode"],
            "heading_calibration": {
                "enabled": c['estimator_mode'] == 'rtk' and c['fusion']['auto_heading_calibration'],
                "offset_rad": getattr(e, 'heading_offset', 0.),
                "path": str(Path(c['run_dir'])/'heading_calibration.json'),
            },
            "estimate_valid": bool(sample),
            "fusion": fusion,
            "ready": bool(ready),
            "capture_ready": capture_block is None,
            "capture_block_reason": capture_block,
            "coordinate_reference": {
                "frame_id": "map",
                "axes": "east_north",
                "origin_wgs84": dict(c["origin"]) if bound else None,
                "map_id": c.get("map_id"),
                "version": c.get("map_version"),
                "reference_point": "gnss_antenna" if c["estimator_mode"] == "rtk" else "base_link",
                "map_offset_xy_m": list(c["map_offset_xy_m"]),
                "antenna_xy_m": list(c["antenna_xy_m"]),
            },
            "grade": e.grade,
            "imu_stream": imu_stream,
            "rtk": rtk_diagnostic,
            "fault": ("Load an outdoor map to bind localization" if not bound else None) or e.fault
            or (None if ready else self.inputs.reason or "localization_unready"),
            "ownership_conflict": self.conflict,
            "active": self.active,
            "diagnostic": {
                "input_reason": self.inputs.reason,
                "estimator_reason": e.reason,
                "fix_at": e.fix_at if math.isfinite(e.fix_at) else None,
                "stable_since": e.stable_since,
                "velocity_valid": e.velocity_valid,
                "initialized": e.initialized,
                "input_ages": {
                    role: now - at for role, (_, at) in self.inputs.values.items()
                },
            },
            "heading": {
                "ready": e.heading_ready(now),
                "source": (
                    "eskf_gyro_magnetic" if fused
                    else "gyro_with_rtk_course" if e.course_heading else "imu_primitive"
                ),
                "body_yaw_enu_rad": (
                    sample["map_pose"]["yaw"] if sample else None
                ) if not fused and e.course_heading else (
                    sample["map_pose"]["yaw"] if fused and sample else e.imu.get("body_yaw_enu_rad")
                ),
                "angle_age_s": None
                if "imu" not in self.inputs.values
                else now - self.inputs.values["imu"][1],
                "rtk_course_age_s": now - e.course_correction_at
                if not fused and e.course_correction_at is not None
                else None,
            },
            "feedback": {
                "ready": e.feedback_ready(now),
                "confirmed": c["feedback_confirmed"],
                "source": "inertial_estimate" if fused else "gnss_primitive+imu_gyro",
                "velocity_accuracy_source": ("eskf" if fused else "receiver_reported"
                                             if reported_speed_accuracy else "deployment_verified_bound"
                                             if c["velocity_accuracy_confirmed"] else "unknown"),
                "speed_accuracy_mps": sample["velocity_accuracy_mps"] if fused and sample else e.fix.get("speed_accuracy_mps") if e.fix else None,
            },
            "position_source": "rtk_imu_eskf" if fused else "gnss_primitive",
            "position_uncertainty_source": "eskf" if fused else rtk_diagnostic.get("position_covariance_source", "UNKNOWN"),
            "velocity_source": "inertial_estimate" if fused else "gnss_primitive",
            "extrinsics": {
                "ready": c["antenna_offset_confirmed"]
                and c["imu"]["mounting_confirmed"]
            },
            "navigation_sample": {
                "schema_version": 1,
                "stamp_s": self.get_clock().now().nanoseconds/1e9-max(0.,now-sample["stamp"]),
                "epoch": self.navigation_epoch+":"+str(e.gap_recoveries),
                "sample_id": format(sample["stamp"], ".9f"),
                "map_pose": dict(sample["map_pose"]),
                "odom_pose": dict(sample["odom_pose"]),
                "reference_point": "gnss_antenna" if c["estimator_mode"] == "rtk" else "base_link",
                "local_frame": "odom",
                "global_frame": "map",
            } if sample and ready else None,
            "pose_age_s": max(0., now-sample['stamp']) if sample else None,
            "pose_stamp_s": sample['stamp'] if sample else None,
            "pose": sample["map_pose"] if sample and e.heading_ready(now) else None,
        }

    def tick(self):
        now = time.monotonic()
        while not self.heading_requests.empty():
            item = self.heading_requests.get_nowait()
            try:
                from .heading_calibration import apply_manual_heading
                if item.get('canceled'):
                    continue
                item['result'] = apply_manual_heading(self.config, self.inputs.engine, item['payload'])
            except (ValueError, TypeError, KeyError, OSError) as error:
                item['error'] = str(error)
            finally:
                item['event'].set()
        self.inputs.imu_health.update(now, self.inputs.imu_stamps())
        if self.config["require_map_reference"] and not self.config.get("map_id"):
            self.status_pub.publish(String(data=json.dumps(self.snapshot(), allow_nan=False)))
            return
        try:
            self.inputs.step(now)
        except InertialContinuityError as error:
            # Reinitialize with invalid readiness rather than extrapolating an
            # unobserved interval or leaving the service silently dead.
            self.get_logger().error(str(error) + "; reinitializing localization")
            self.inputs.engine.reset_gap("inertial_continuity_lost")
        e = self.inputs.engine
        if self.count_publishers(self.odom.topic_name) > 1:
            self.conflict = True
        sample = e.sample(now)
        if sample and sample["stamp"] > self.last_publish:
            self.last_publish = sample["stamp"]
            from rclpy.duration import Duration

            stamp = (
                self.get_clock().now()
                - Duration(seconds=max(0.0, now - sample["stamp"]))
            ).to_msg()
            p, v = sample["odom_pose"], sample["twist"]
            o = Odometry()
            o.header.stamp = stamp
            o.header.frame_id = "odom"
            o.child_frame_id = "base_link"
            o.pose.pose.position.x = p["x"]
            o.pose.pose.position.y = p["y"]
            o.pose.pose.orientation.z = math.sin(p["yaw"] / 2)
            o.pose.pose.orientation.w = math.cos(p["yaw"] / 2)
            o.twist.twist.linear.x = v["linear_x"]
            o.twist.twist.linear.y = v["linear_y"]
            o.twist.twist.angular.z = v["angular_z"]
            fused = isinstance(e, FusionFeedback)
            o.pose.covariance[0] = o.pose.covariance[7] = e.fix["hacc_m"] ** 2
            o.pose.covariance[35] = (
                math.radians(self.config["imu"]["yaw_std_deg"] or 180) ** 2
            )
            o.twist.covariance[0] = o.twist.covariance[7] = (
                e.fix["speed_accuracy_mps"] ** 2
            )
            o.twist.covariance[35] = 1e6
            for i in (14, 21, 28):
                o.pose.covariance[i] = o.twist.covariance[i] = 1e6
            if fused:
                s = e.filter.state
                from .eskf import skew, yaw_jacobian
                arm = np.asarray(self.config["fusion"]["imu_xyz_m"])
                J = np.zeros((3, 15)); J[:, :3] = np.eye(3)
                J[:, 6:9] = s.R @ skew(arm)
                pose_cov = J @ s.P @ J.T
                # Local frame uses the initial orientation, not map coordinates.
                local_cov = e.local_rotation.T @ pose_cov @ e.local_rotation
                for i in range(2):
                    for j in range(2):
                        o.pose.covariance[6*i+j] = float(local_cov[i,j])
                yaw_gradient = yaw_jacobian(s.R)
                o.pose.covariance[35] = float(yaw_gradient @ s.P[6:9,6:9] @ yaw_gradient)
                body_cov = np.asarray(sample["velocity_covariance"])
                for i in range(2):
                    for j in range(2):
                        o.twist.covariance[6*i+j] = float(body_cov[i,j])
            self.odom.publish(o)
            transforms = [
                self.transform(stamp, "odom", "base_link", p["x"], p["y"], p["yaw"])
            ]
            if self.capture_block_reason(now, sample) is None or (
                (fused or e.ready(now)) and self.active and not self.conflict
            ):
                g = sample["map_pose"]
                angle = wrap(g["yaw"] - p["yaw"])
                c, s = math.cos(angle), math.sin(angle)
                transforms.append(
                    self.transform(
                        stamp,
                        "map",
                        "odom",
                        g["x"] - c * p["x"] + s * p["y"],
                        g["y"] - s * p["x"] - c * p["y"],
                        angle,
                    )
                )
                msg = PoseWithCovarianceStamped()
                msg.header.stamp = stamp
                msg.header.frame_id = "map"
                msg.pose.pose.position.x = g["x"]
                msg.pose.pose.position.y = g["y"]
                msg.pose.pose.orientation.z = math.sin(g["yaw"] / 2)
                msg.pose.pose.orientation.w = math.cos(g["yaw"] / 2)
                msg.pose.covariance = list(o.pose.covariance)
                if fused:
                    for i in range(2):
                        for j in range(2):
                            msg.pose.covariance[6*i+j] = float(pose_cov[i,j])
                self.pose_pub.publish(msg)
            if not self.conflict:
                self.tf_pub.publish(TFMessage(transforms=transforms))
        self.status_pub.publish(
            String(data=json.dumps(self.snapshot(), allow_nan=False))
        )

    def destroy_node(self):
        self.active = False
        self.http.shutdown()
        self.http.server_close()
        super().destroy_node()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--config", required=True)
    args = p.parse_args()
    c = validate(json.loads(Path(args.config).read_text()))
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Localizer(c)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    try:
        while not stopping:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
