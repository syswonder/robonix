"""ROS-shaped observations -> estimator input. Never reads device bytes."""

import math
from collections import deque
import numpy as np
from .geometry import quaternion_matrix, wrap
from .estimator import RtkImuFeedback


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def stamp_key(stamp):
    return stamp.sec, stamp.nanosec


def enum_name(message, prefix, value, fallback):
    return next((name.removeprefix(prefix) for name in dir(message)
                 if name.startswith(prefix) and getattr(message, name) == value), fallback)


def finite_or_none(value):
    return value if math.isfinite(value) else None


class Inputs:
    def __init__(self, config):
        self.config = config
        from .fusion import FusionFeedback, IMU_GAP_S
        from .imu_health import ImuHealth
        engine = FusionFeedback if config["estimator_mode"] == "eskf" else RtkImuFeedback
        self.engine = engine(config["origin"], config)
        self.imu_health = ImuHealth(IMU_GAP_S if engine is FusionFeedback else config['imu']['timeout_s'],
                                    config['imu']['timeout_s'])
        self.inertial_queue = deque()
        self.last_inertial_stamp = -math.inf
        self.imu_generation = None
        self.values = {}
        self.history = {"gnss_fix": {}, "gnss_velocity": {}}
        self.reason = "waiting_for_primitive_data"

    def imu_stamps(self):
        role = 'inertial' if self.config['estimator_mode'] == 'eskf' else 'gyro'
        return {key: self.values.get(name, (None, None))[1]
                for key, name in [('raw', role), ('attitude', 'imu')]}

    def imu_diagnostics(self, now):
        status = self.fresh('imu_status', now, self.config['sensor_timeout_s'])
        connected = status.get('serial_connected') if status else None
        result = self.imu_health.snapshot(now, self.imu_stamps(), connected)
        imu = self.fresh('imu', now, self.config['imu']['timeout_s'])
        yaw = None
        if imu is not None and imu.orientation_covariance[0] != -1:
            q = imu.orientation
            norm = sum(v*v for v in (q.x, q.y, q.z, q.w))
            if math.isfinite(norm) and abs(norm-1) < .05:
                rotation = quaternion_matrix(q.x/math.sqrt(norm), q.y/math.sqrt(norm),
                                             q.z/math.sqrt(norm), q.w/math.sqrt(norm))
                yaw = math.degrees(math.atan2(rotation[1, 0], rotation[0, 0]))
        return {**result, 'yaw_deg': yaw}

    def rtk_diagnostics(self, now):
        status = self.fresh('rtk_status', now)
        if status is None:
            return {'state': 'STALE', 'horizontal_accuracy_m': None}
        fix = self.fresh('gnss_fix', now)
        accuracy = None
        if fix is not None and fix.status.status >= 0 and fix.position_covariance_type != 0:
            covariance = fix.position_covariance
            if all(math.isfinite(covariance[i]) and covariance[i] > 0 for i in (0, 4)):
                accuracy = math.sqrt(max(covariance[0], covariance[4]))
        return {
            'state': enum_name(status, 'STATE_', status.state, 'UNKNOWN_QUALITY'),
            'receiver_quality': status.receiver_quality if status.receiver_quality != status.QUALITY_UNKNOWN else None,
            'satellites': status.satellites if status.satellites != status.SATELLITES_UNKNOWN else None,
            'position_covariance_source': enum_name(
                status, 'COVARIANCE_SOURCE_', status.position_covariance_source, 'UNKNOWN'),
            'correction_state': enum_name(status, 'CORRECTION_', status.correction_state, 'UNKNOWN'),
            'corrections_fresh': bool(status.corrections_fresh),
            **{key: finite_or_none(getattr(status, key)) for key in (
                'hdop', 'differential_age_s', 'correction_age_s', 'fix_age_s', 'measurement_age_s')},
            'horizontal_accuracy_m': accuracy,
        }


    def put(self, role, message, now, ros_now):
        stamp = seconds(message.header.stamp) if hasattr(message, "header") else ros_now
        age = ros_now - stamp
        if not math.isfinite(age) or age < -0.1:
            return
        if role == "imu_status" and self.config["estimator_mode"] == "eskf":
            generation = message.get("generation")
            if generation is not None and self.imu_generation is not None and generation != self.imu_generation:
                self.inertial_queue.clear()
                self.last_inertial_stamp = -math.inf
                # Reconnection is a transport event, not loss of calibration.
                self.engine.check_timeout(now)
            if generation is not None:
                self.imu_generation = generation
        if role == "inertial":
            if self.config["require_map_reference"] and not self.config.get("map_id"):
                self.values[role] = (message, now-max(0.0, age))
                return
            if stamp <= self.last_inertial_stamp:
                self.engine.dropped_samples += 1
                return
            self.last_inertial_stamp = stamp
            if len(self.inertial_queue) >= 500:
                self.inertial_queue.popleft()
                self.engine.dropped_samples += 1
            self.inertial_queue.append((message, now-max(0.0, age)))
        self.values[role] = (message, now - max(0.0, age))
        if role in self.history:
            self.history[role][stamp_key(message.header.stamp)] = self.values[role]
            while len(self.history[role]) > 40:
                self.history[role].pop(next(iter(self.history[role])))

    def fresh(self, role, now, limit=None):
        item = self.values.get(role)
        return (
            item[0]
            if item and 0 <= now - item[1] < (limit or self.config["sensor_timeout_s"])
            else None
        )

    def invalidate(self, reason):
        self.reason = reason
        if self.config["estimator_mode"] == "eskf":
            self.engine.invalidate_gnss(reason)
            return
        self.engine.grade = None
        self.engine.velocity_valid = False
        self.engine.stable_since = None
        self.engine.fixed_since = None

    def update_gnss(self, status, now, timeout):
        config = self.config
        engine = self.engine
        fp = self.history["gnss_fix"].get(stamp_key(status.fix_stamp))
        vp = self.history["gnss_velocity"].get(stamp_key(status.velocity_stamp))
        if not all(item and 0 <= now - item[1] < timeout for item in (fp, vp)):
            # ROS can deliver status ahead of the samples it refers to.
            def nearby_stamp(role, stamp):
                item = self.values.get(role)
                return (item is not None and abs(seconds(stamp) - seconds(item[0].header.stamp))
                        < config["sensor_timeout_s"])

            usable = engine.gnss_usable if config["estimator_mode"] == "eskf" else engine.position_ready(now)
            if not (usable and 0 <= now - engine.fix_at < config["sensor_timeout_s"]
                    and nearby_stamp("gnss_fix", status.fix_stamp)
                    and nearby_stamp("gnss_velocity", status.velocity_stamp)):
                self.invalidate("gnss_stream_stale")
            return

        fix, fix_at = fp
        velocity = vp[0]
        accuracy = status.speed_accuracy_mps
        if not math.isfinite(accuracy) or accuracy <= 0:
            accuracy = config["velocity_accuracy_mps"] if config["velocity_accuracy_confirmed"] else None
        if fix.status.status < 0:
            self.invalidate("gnss_quality_or_epoch_stale")
        elif fix.position_covariance_type == 0:
            self.invalidate("position_uncertainty_unknown; require receiver GST or equivalent")
        elif accuracy is None:
            self.invalidate("velocity_accuracy_unverified; no receiver accuracy or deployment bound")
        elif velocity.header.frame_id != "gnss_enu":
            self.invalidate("velocity_frame_not_ENU")
        else:
            cov = fix.position_covariance
            if not all(math.isfinite(cov[i]) and cov[i] > 0 for i in (0, 4)):
                self.invalidate("invalid_gnss_measurement")
                return
            fixed = status.state == status.STATE_RTK_FIXED
            engine.update_fix({
                "latitude": fix.latitude,
                "longitude": fix.longitude,
                "hacc_m": math.sqrt(max(cov[0], cov[4])),
                "valid": True,
                "differential": True,
                "fixed": fixed,
                "float": not fixed,
                "gga_quality": 4 if fixed else 5,
                "correction_age_s": finite_or_none(status.correction_age_s),
                "vel_e_mps": velocity.twist.linear.x,
                "vel_n_mps": velocity.twist.linear.y,
                "speed_accuracy_mps": accuracy,
                "tow_ms": status.solution_epoch_ms,
            }, fix_at)
            self.reason = engine.reason

    def step(self, now):
        c = self.config
        t = max(c["sensor_timeout_s"], c["fusion"]["history_s"]) if c["estimator_mode"] == "eskf" else c["sensor_timeout_s"]
        e = self.engine
        fused = c["estimator_mode"] == "eskf"
        rtk = self.fresh("rtk_status", now, t)
        if rtk is None:
            self.invalidate("gnss_stream_stale")
        elif (rtk.state not in (rtk.STATE_RTK_FIXED, rtk.STATE_RTK_FLOAT)
              or not (rtk.fix_stamp_valid and rtk.velocity_stamp_valid
                      and rtk.velocity_matches_fix and rtk.solution_epoch_valid)):
            self.invalidate("gnss_quality_or_epoch_stale")
        else:
            elapsed = now - self.values["rtk_status"][1]
            ages = (rtk.fix_age_s, rtk.measurement_age_s, rtk.velocity_age_s)
            if not all(0 <= age and age + elapsed < t for age in ages):
                self.invalidate("gnss_quality_or_epoch_stale")
            else:
                self.update_gnss(rtk, now, t)
        imu = self.fresh("imu", now, c["imu"]["timeout_s"])
        gyro = self.fresh("gyro", now, c["imu"]["timeout_s"])
        status = self.fresh("imu_status", now, max(1.5, t))
        mounted = (
            c["imu"]["mounting_confirmed"]
            and c["imu"]["base_from_imu_rotation"] is not None
        )
        body_yaw = body_rate = None
        world_body = None
        angle_at = self.values.get("imu", (None, -math.inf))[1]
        gyro_at = self.values.get("gyro", (None, -math.inf))[1]
        if mounted:
            rotation = np.asarray(c["imu"]["base_from_imu_rotation"])
            if gyro is not None and status and status.get("serial_connected") is True:
                raw = np.array([gyro.vector.x, gyro.vector.y, gyro.vector.z])
                if np.isfinite(raw).all():
                    body_rate = float((rotation @ raw)[2])
            if (
                imu is not None
                and (fused or not e.course_heading or not e.initialized)
                and status
                and status.get("valid") is True
                and imu.orientation_covariance[0] != -1
            ):
                q = imu.orientation
                norm = sum(x * x for x in (q.x, q.y, q.z, q.w))
                if (
                    math.isfinite(norm)
                    and abs(norm - 1) < 0.05
                    and c["imu"]["reference_confirmed"]
                ):
                    world_sensor = quaternion_matrix(
                        q.x / math.sqrt(norm),
                        q.y / math.sqrt(norm),
                        q.z / math.sqrt(norm),
                        q.w / math.sqrt(norm),
                    )
                    world_body = world_sensor @ rotation.T
                    body_yaw = wrap(
                        math.atan2(world_body[1, 0], world_body[0, 0])
                        - c["imu"]["magnetic_declination_rad"]
                    )
        # A fixed RTK solution plus a usable magnetic heading is enough to
        # initialise; per-boot heading confirmation was removed (2026-11-13).
        ready = body_yaw is not None
        if world_body is not None:
            decl = -c["imu"]["magnetic_declination_rad"]
            co, si = math.cos(decl), math.sin(decl)
            world_body = np.array([[co,-si,0],[si,co,0],[0,0,1]]) @ world_body
        observation = {
            "ready": ready,
            "body_rotation": world_body,
            "body_yaw_enu_rad": body_yaw,
            "body_yaw_rate_rps": body_rate,
            "angle_at": angle_at,
            "gyro_at": gyro_at,
        }
        e.update_imu(observation, now)
        if fused:
            while self.inertial_queue:
                raw, at = self.inertial_queue.popleft()
                frame_mismatch = imu is not None and raw.header.frame_id != imu.header.frame_id
                if frame_mismatch or not mounted or now-at >= c["imu"]["timeout_s"] or raw.orientation_covariance[0] != -1:
                    # Bad/old packets must not destroy an otherwise valid RTK estimate.
                    e.dropped_samples += 1
                    continue
                v = lambda value: np.array([value.x, value.y, value.z])
                e.raw(rotation @ v(raw.linear_acceleration), rotation @ v(raw.angular_velocity), at)
            e.check_timeout(now)
        return observation
