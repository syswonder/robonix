# SPDX-License-Identifier: MulanPSL-2.0
"""Conservative mapping guard: require review after a large odom innovation.

A large loop correction may be correct. Pause checkpoints for review while SLAM continues.
"""
import logging
import json
from .slam_review import ReviewEvidence, stamp_ns
from .mapping_health import mapping_health
import math
import os
import time
from collections import deque
from .slam_motion import advance


class PoseCorrection(str):
    """Reviewable innovation, distinct from invalid pose or odometry."""


class PoseJumpGuard:
    def __init__(self, max_translation=.5, max_yaw=math.radians(15)):
        self.max_translation, self.max_yaw = max_translation, max_yaw
        self.previous = None

    def update(self, stamp, pose, odom):
        if not all(math.isfinite(float(v)) for v in (*pose,*odom)):
            return "nonfinite mapping pose or odometry"
        previous = self.previous
        if previous and stamp <= previous[0]:
            return None
        self.previous = (stamp,pose,odom)
        if previous is None:
            return None
        expected = advance(previous[1],previous[2],odom)
        distance = math.hypot(pose[0]-expected[0],pose[1]-expected[1])
        yaw = abs(math.atan2(math.sin(pose[2]-expected[2]),math.cos(pose[2]-expected[2])))
        if distance > self.max_translation or yaw > self.max_yaw:
            logging.getLogger(__name__).warning(
                "SLAM guard evidence (x,y,yaw_rad) prev_stamp=%s stamp=%s "
                "prev_pose=%s prev_odom=%s pose=%s odom=%s predicted=%s "
                "distance_m=%.6f yaw_rad=%.6f",
                previous[0], stamp, previous[1], previous[2], pose, odom,
                expected, distance, yaw)
            return PoseCorrection(f"mapping correction exceeds review threshold ({distance:.2f} m, {math.degrees(yaw):.1f} deg)")
        return None


class OdomJumpGuard:
    """Reject persistent odometry faults, while tolerating one-frame glitches."""
    def __init__(self, max_speed=2., max_yaw_rate=3., min_interval_s=.05,
                 window_s=.3, confirmations=2):
        if not all(math.isfinite(v) and v > 0 for v in
                   (max_speed, max_yaw_rate, min_interval_s, window_s)):
            raise ValueError("odometry speed limits and intervals must be finite and positive")
        if confirmations < 1 or int(confirmations) != confirmations:
            raise ValueError("confirmations must be a positive integer")
        self.max_speed, self.max_yaw_rate = max_speed, max_yaw_rate
        self.min_interval_s, self.window_s = min_interval_s, window_s
        self.confirmations = int(confirmations)
        self.previous = None
        self.history = deque()
        self._violations = 0

    def update(self, stamp, pose, twist=None):
        if not all(math.isfinite(v) for v in (stamp, *pose)):
            return "nonfinite odometry during mapping"
        if twist is not None and not all(math.isfinite(v) for v in twist):
            return "nonfinite odometry twist during mapping"
        previous = self.previous
        if previous is not None and stamp == previous[0]:
            return None
        if previous is not None and stamp < previous[0]:
            return "odometry time moved backwards during mapping"
        self.previous = (stamp, pose, twist)
        self.history.append(self.previous)
        if previous is None:
            return None
        dt = stamp - previous[0]
        interval = max(dt, self.min_interval_s)
        dx, dy = pose[0] - previous[1][0], pose[1] - previous[1][1]
        step_speed = math.hypot(dx, dy) / interval
        step_yaw = abs(math.atan2(math.sin(pose[2] - previous[1][2]),
                                  math.cos(pose[2] - previous[1][2]))) / interval
        while len(self.history) > 1 and stamp - self.history[1][0] >= self.window_s:
            self.history.popleft()
        anchor_stamp, anchor_pose, _ = self.history[0]
        elapsed = stamp - anchor_stamp
        window_speed = math.hypot(pose[0] - anchor_pose[0],
                                  pose[1] - anchor_pose[1]) / max(elapsed, self.min_interval_s)
        window_yaw = abs(math.atan2(math.sin(pose[2] - anchor_pose[2]),
                                    math.cos(pose[2] - anchor_pose[2]))) / max(elapsed, self.min_interval_s)
        measured_speed = max(step_speed if dt >= self.min_interval_s else 0., window_speed)
        measured_yaw = max(step_yaw if dt >= self.min_interval_s else 0., window_yaw)
        reported_speed = None
        reported_yaw = None
        if twist is not None:
            reported_speed = math.hypot(twist[0], twist[1])
            reported_yaw = abs(twist[2])
        # A large persistent offset is a reset even when the following samples
        # are stationary. A small isolated spike needs confirmation.
        displacement = math.hypot(dx, dy)
        yaw_step = abs(math.atan2(math.sin(pose[2] - previous[1][2]),
                                  math.cos(pose[2] - previous[1][2])))
        hard_reset = (displacement >= 2.0 or yaw_step >= 1.0 or (dt < self.min_interval_s * 2 and (displacement >= max(.5, self.max_speed * .25) or yaw_step >= .5)))
        measured_bad = measured_speed > self.max_speed or measured_yaw > self.max_yaw_rate
        reported_bad = reported_speed is not None and (reported_speed > self.max_speed or reported_yaw > self.max_yaw_rate)
        if hard_reset or (measured_bad and (reported_bad or twist is None)):
            self._violations += 1
        else:
            self._violations = 0
        if hard_reset or self._violations >= self.confirmations:
            return (f"odometry reset or implausible motion ({measured_speed:.2f} m/s, "
                    f"{measured_yaw:.2f} rad/s; twist={reported_speed!r})")
        return None


class RuntimeGuard:
    """Observe native SLAM poses, pairing each with odom at its scan time."""
    def __init__(self, node, session, ops):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from tf2_ros import Buffer, TransformListener
        from rclpy.duration import Duration
        self.buffer = Buffer(cache_time=Duration(seconds=60))
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.session, self.ops = session, ops
        self.pending = deque()
        self.pose_fault = None
        self.latest_scan = None
        self.session_id = None
        self.guard = PoseJumpGuard()
        self.odom_guard = self.new_odom_guard()
        self.odom_fault = None
        self.subscription = node.create_subscription(PoseWithCovarianceStamped, "/pose", self.observe, 100)
        # Run in the ROS executor, independently of checkpoint serialization.
        from std_msgs.msg import Int64MultiArray, String
        self.sim_time = ops._use_sim_time
        self.progress_subscription = node.create_subscription(
            Int64MultiArray, "/slam_toolbox/mapping_progress", self.observe_progress, qos_profile_sensor_data)
        self.gate_subscription = node.create_subscription(
            String, "/slam_scan_gate/status", self.observe_gate, 1)
        self.truth = deque(maxlen=2048)
        if ops._use_sim_time:
            from rosgraph_msgs.msg import Clock
            self.clock_subscription = node.create_subscription(
                Clock, "/clock", self.observe_clock, qos_profile_sensor_data)
            self.truth_subscription = node.create_subscription(
                Odometry, "/webots/ground_truth/odom", self.observe_truth, qos_profile_sensor_data)
        self.retry_timer = node.create_timer(.05, self.retry_pending)
        self.scan_subscription = node.create_subscription(LaserScan, ops._scan_topic,
            self.observe_scan, qos_profile_sensor_data)
        self.odom_subscription = node.create_subscription(Odometry,
            os.environ.get("MAPPING_ODOM_TOPIC","/odom"),self.observe_odom, 50)

    @staticmethod
    def new_odom_guard():
        return OdomJumpGuard(float(os.environ.get("MAPPING_MAX_ODOM_SPEED_MPS","2")),
                             float(os.environ.get("MAPPING_MAX_ODOM_YAW_RATE","3")))

    def observe_clock(self, msg):
        with self.session._lock:
            stamp = stamp_ns(msg.clock)
            if stamp != getattr(self, "clock_ns", None):
                self.clock_ns = stamp
                self.clock_at = time.monotonic()

    def observe_gate(self, msg):
        try:
            gate = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        with self.session._lock:
            if isinstance(gate, dict):
                self.gate_status = gate, time.time(), time.monotonic()

    def observe_scan(self, msg):
        self.latest_scan = msg
        with self.session._lock:
            if self.session._state.get("review_pending") and any(
                    math.isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges):
                stamp = stamp_ns(msg.header.stamp)
                self.review.record("Lidar", stamp)
                if self.session._state.get("paused") and self.guard.previous:
                    self.review.paused_scan(stamp, self.guard.previous[0])

    def observe_progress(self, msg):
        with self.session._lock:
            if self.session._state.get("review_pending") and len(msg.data) == 2:
                self.review.progress(*msg.data)

    def _latest_tf(self, label):
        from rclpy.time import Time
        from tf2_ros import TransformException
        from .slam_motion import tuple_from_transform
        frames = ((self.ops._map_frame, self.ops._odom_frame) if label == "map"
                  else (self.ops._odom_frame, self.ops._base_frame))
        try:
            tf = self.buffer.lookup_transform(*frames, Time())
        except TransformException:
            return None
        return stamp_ns(tf.header.stamp), tuple_from_transform(tf)

    def observe_truth(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        with self.session._lock:
            self.truth.append((stamp, (p.x, p.y, yaw)))

    def _nearest_truth(self, stamp):
        # Diagnostics only. Never substitute a stale pose or feed truth into SLAM.
        sample = min(getattr(self, "truth", ()), key=lambda x: abs(x[0]-stamp), default=None)
        if sample and abs(sample[0]-stamp) <= 100_000_000:
            return sample
        return None

    def observe_odom(self,msg):
        with self.session._lock:
            if not self._active() or self.odom_fault:
                return
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            pose = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
            twist_msg = getattr(msg, "twist", None)
            twist = None if twist_msg is None else (
                twist_msg.twist.linear.x, twist_msg.twist.linear.y,
                twist_msg.twist.angular.z)
            self.odom_fault = self.odom_guard.update(
                msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9, pose, twist)
            if self.odom_fault:
                self.session._wake.set()
            elif self.session._state.get("review_pending"):
                self.review.record("Odometry", stamp_ns(msg.header.stamp))

    def sensor_metadata(self):
        from rclpy.time import Time
        scan = self.latest_scan
        if scan is None:
            raise RuntimeError("laser metadata unavailable")
        transform = self.buffer.lookup_transform(self.ops._base_frame,scan.header.frame_id,Time())
        t,q = transform.transform.translation,transform.transform.rotation
        return {"frame_id": scan.header.frame_id, "count": len(scan.ranges),
                "angle_min": scan.angle_min, "angle_increment": scan.angle_increment,
                "range_min": scan.range_min, "range_max": scan.range_max,
                "translation": [t.x,t.y,t.z], "rotation": [q.x,q.y,q.z,q.w]}

    def _active(self):
        # All monitor state is protected by the short session state lock.
        # Never take operation_lock here: the writer holds it during disk I/O.
        state = self.session._state
        if state["state"] not in {"mapping", "saving"} and not state.get("review_pending"):
            return False
        if self.session_id != state["session_id"]:
            self.session_id = state["session_id"]
            self.guard = PoseJumpGuard()
            self.odom_guard = self.new_odom_guard()
            self.pending.clear()
            self._missed_tf = None
            self._awaiting_fresh_tf = False
            self.review = None
            self.pose_fault = self.odom_fault = None
            anchor = self.session._metadata.get("guard_anchor")
            if anchor:
                self.pose_fault = self.guard.update(anchor["stamp"], anchor["pose"], anchor["odom"])
        return True

    def observe(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        with self.session._lock:
            if not self._active() or self.pose_fault:
                return
            self.pending.append((stamp, pose, time.monotonic()))
            self._drain()

    def _lookup(self, stamp):
        from rclpy.time import Time
        from tf2_ros import TransformException
        from .slam_motion import tuple_from_transform
        try:
            tf = self.buffer.lookup_transform(self.ops._odom_frame, self.ops._base_frame,
                                              Time(nanoseconds=stamp))
        except TransformException:
            return None
        return tuple_from_transform(tf)

    def _drain(self):
        while self.pending and not self.pose_fault:
            stamp, pose, received = self.pending[0]
            previous = self.guard.previous
            if previous and stamp <= previous[0]:
                self.pending.popleft()
                continue
            odom = self._lookup(stamp)
            if odom is None:
                # Do not block the executor waiting for its own TF callbacks.
                if len(self.pending) <= 100 and time.monotonic() - received < 1.:
                    break
                logging.getLogger(__name__).warning(
                    "SLAM guard missing odom TF stamp=%s pending=%d", stamp, len(self.pending))
                self._missed_tf = stamp
                self._awaiting_fresh_tf = True
                self.pending.popleft()
                continue
            self.pending.popleft()
            if previous and stamp - previous[0] > 2_000_000_000:
                logging.getLogger(__name__).warning(
                    "SLAM guard observation gap %.3fs state=%s; checking against last valid pose",
                    (stamp - previous[0])*1e-9, self.session._state["state"])
            if previous and self._awaiting_fresh_tf:
                logging.getLogger(__name__).warning("Guard resumed after dropped TF at stamp=%s", stamp)
            self._awaiting_fresh_tf = False
            self.pose_fault = self.guard.update(stamp, pose, odom)
            if isinstance(self.pose_fault, PoseCorrection):
                logging.getLogger(__name__).warning(
                    "SLAM correction stamp=%s dt_s=%.6f state=%s queue_age_s=%.6f "
                    "pending=%d prev_truth=%s truth=%s",
                    stamp, (stamp-previous[0])*1e-9, self.session._state["state"],
                    time.monotonic()-received, len(self.pending),
                    self._nearest_truth(previous[0]), self._nearest_truth(stamp))
            if self.pose_fault:
                self.session._wake.set()

    def acknowledge_correction(self):
        # Called under the session lock after a protection is latched. The
        # fault remains recorded in the session error, while live evidence is
        # reset so review_blocker can validate fresh data before resume.
        self.review = ReviewEvidence(self.guard.previous[0] if self.guard.previous else 0)
        self.pose_fault = None
        self.odom_fault = None

    def review_blocker(self):
        """Called under the session lock. Keep the last valid motion reference."""
        fault = self.odom_fault or self.pose_fault
        if fault:
            return str(fault)
        if self.pending or self._awaiting_fresh_tf:
            return "Waiting for odometry TF for the latest mapping scan."
        gate, received, arrival = getattr(self, "gate_status", (None, 0., 0.))
        if not gate or time.monotonic() - arrival > 5.:
            return "Mapping scan gate status missing or stale."
        health = mapping_health({"state": "mapping", "started_at": 0.}, gate, received)
        if health["code"] != "healthy":
            return health["title"] + " " + health["detail"]
        clock = getattr(self, "clock_ns", 0) if self.sim_time else time.time_ns()
        if not clock or (self.sim_time and time.monotonic() - self.clock_at > 3.):
            return "Waiting for a live simulation clock."
        return self.review.blocker(clock, self.guard.previous, self._lookup, self._latest_tf)

    def retry_pending(self):
        with self.session._lock:
            if self.pending and self._active():
                self._drain()

    def __call__(self):
        # A fault stays latched even if the pose recovers before commit.
        with self.session._lock:
            if self._active():
                self._drain()
                return self.odom_fault or self.pose_fault

    def verify_for_commit(self):
        """Wait only for poses already received when verification starts.

        The saving thread can wait, but it must release the state lock so ROS
        callbacks can supply TF and latch faults. A gap rejects a save without
        declaring SLAM divergence or replacing the last verified checkpoint.
        """
        cutoff = time.monotonic()
        deadline = cutoff + 1.
        while True:
            with self.session._lock:
                if not self._active():
                    raise RuntimeError("Cannot verify snapshot outside an active mapping session")
                self._drain()
                reason = self.odom_fault or self.pose_fault
                if reason:
                    return reason
                if self._missed_tf is not None:
                    missed = self._missed_tf
                    self._missed_tf = None
                    raise RuntimeError(f"Cannot verify snapshot: missing odom TF at {missed}")
                if not self.pending or self.pending[0][2] > cutoff:
                    if self._awaiting_fresh_tf:
                        raise RuntimeError("Cannot verify snapshot: waiting for fresh odom TF")
                    return None
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError("Cannot verify snapshot: timed out waiting for odom TF")
            time.sleep(min(.02, remaining))
