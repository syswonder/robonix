"""RTK position/receiver ground velocity + measured IMU yaw/rate; no external odometry input.

Local pose integrates receiver ground velocity velocity and gyro only. Global pose is the latest
accepted GNSS position. Legacy mode extrapolates receiver ground velocity and corrects the
antenna arm; rtk mode reports the antenna fix directly. Their transform separates GNSS
corrections from continuous odom.
No accelerometer integration or commanded-velocity feedback is used.
"""

import math

from .geometry import enu, wrap
from .quality import fix_grade
from .heading_calibration import HeadingCalibration


def rotate(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


class RtkImuFeedback:
    def __init__(self, anchor, config):
        self.anchor, self.config = anchor, config
        # Reuse the saved heading calibration without coupling it to position.
        self.heading_offset = (HeadingCalibration(config).target
                               if config['estimator_mode'] == 'rtk'
                               and config['fusion'].get('auto_heading_calibration') else 0.0)
        self.fix = None
        self.grade = None
        self.fix_at = -math.inf
        self.last_tow = None
        self.stable_since = None
        self.previous_fix = None
        self.position = self.antenna_velocity = None
        self.velocity_valid = False
        self.imu = {}
        self.fault = None
        self.initialized = False
        self.x = self.y = self.yaw = 0.0
        self.last_gyro_at = None
        self.last_rate = None
        self.last_velocity = None
        self.last_map_rotation = None
        self.course_heading = config["imu"].get("course_heading", False)
        self.fixed_since = None
        self.course_epoch = None
        self.course_correction_at = None
        self.fix_interval = 0.0
        self.output = None
        self.reason = "waiting_for_rtk_and_imu"
        self.gap_recoveries = 0
        self.last_jump_at = -math.inf
        self.jump_streak = 0

    def update_fix(self, fix, received):
        self.fix = dict(fix)
        grade = fix_grade(fix, self.config)
        velocity = tuple(
            fix.get(k) for k in ("vel_e_mps", "vel_n_mps", "speed_accuracy_mps")
        )
        velocity_ok = all(
            isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
            for v in velocity
        )
        velocity_ok = (
            velocity_ok and 0 < velocity[2]
        )
        if grade is None or not velocity_ok:
            self.fixed_since = None
            self.grade, self.stable_since, self.velocity_valid = None, None, False
            self.reason = (
                "gnss_quality_unusable" if grade is None else "gnss_velocity_unusable"
            )
            return  # Invalid receiver time must not seed the usable-fix replay guard.
        tow = fix["tow_ms"]
        if tow == self.last_tow:
            return
        if self.last_tow is not None and tow < self.last_tow:
            if not (self.last_tow >= 604799000 and tow < 1000):
                self.fault = "gnss_epoch_reversed; inspect receiver and restart"
                return
        self.last_tow = tow
        position = enu(fix["latitude"], fix["longitude"], self.anchor)
        if self.previous_fix:
            old, old_velocity, old_at = self.previous_fix
            dt = received - old_at
            predicted = (old[0] + old_velocity[0] * dt, old[1] + old_velocity[1] * dt)
            # Field demo tolerance: a single outlier is dropped without
            # latching; only a persistent jump streak stops the robot.
            limit = 2.0 if grade == "fixed" else max(2.0, 3 * fix["hacc_m"])
            if dt < 0 or math.dist(position, predicted) > limit:
                self.fixed_since = None
                self.jump_streak = (
                    self.jump_streak + 1 if received - self.last_jump_at < 120 else 1
                )
                self.last_jump_at = received
                if self.jump_streak >= 4:
                    self.fault = "gnss_position_jump; inspect RTK and restart"
                return
        # Both grades already passed the quality gate; swapping fixed/float
        # is not a fresh startup and must not reset the stabilization clock.
        if (
            self.grade is None
            or received - self.fix_at >= self.config["sensor_timeout_s"]
        ):
            self.stable_since = received
        self.jump_streak = 0
        self.fix_interval = received - self.fix_at
        if grade != "fixed":
            self.fixed_since = None
        elif self.fixed_since is None or not 0 < self.fix_interval <= 1.1:
            self.fixed_since = received
        self.grade, self.fix_at, self.velocity_valid = grade, received, True
        self.position, self.antenna_velocity = position, velocity[:2]
        self.previous_fix = (position, velocity[:2], received)

    def correct_course(self, now, rate):
        """Trim gyro yaw once per qualified RTK epoch during forward travel."""
        if self.course_epoch == self.last_tow:
            return
        self.course_epoch = self.last_tow
        if (self.fixed_since is None or self.fix_at - self.fixed_since < 1.0 - 1e-6
                or now - self.fix_at > 1.1 or abs(rate) >= 0.15):
            return
        east, north = self.antenna_velocity
        heading = wrap(self.yaw + self.last_map_rotation)
        arm_x, arm_y = rotate(*self.config["antenna_xy_m"], heading)
        east, north = east + rate * arm_y, north - rate * arm_x
        threshold = max(
            self.config.get("course_min_speed_mps", 0.25),
            self.config.get("course_speed_accuracy_factor", 3.0)
            * self.fix["speed_accuracy_mps"],
        )
        if math.hypot(east, north) < threshold:
            return
        error = wrap(math.atan2(north, east) - heading)
        # GNSS observes travel direction. Large disagreement may be reverse or crab motion.
        if abs(error) <= math.radians(35):
            gain = -math.expm1(-self.fix_interval / 3.0)
            limit = math.radians(3) * self.fix_interval
            self.yaw = wrap(self.yaw + max(-limit, min(limit, gain * error)))
            self.course_correction_at = now

    def position_ready(self, now):
        return bool(
            self.grade
            and self.velocity_valid
            and self.position is not None
            and 0 <= now - self.fix_at < self.config["sensor_timeout_s"]
        )

    def heading_ready(self, now):
        cfg = self.config["imu"]
        if self.course_heading and self.initialized:
            return bool(not self.fault and self.last_gyro_at is not None
                        and 0 <= now - self.last_gyro_at <= 0.5)
        return bool(
            self.imu.get("ready")
            and self.imu.get("body_yaw_enu_rad") is not None
            and abs(now - self.imu.get("angle_at", -math.inf)) < cfg["timeout_s"]
        )

    def update_imu(self, observation, now):
        if observation.get('body_yaw_enu_rad') is not None and self.heading_offset:
            observation = {**observation, 'body_yaw_enu_rad':
                           wrap(observation['body_yaw_enu_rad'] + self.heading_offset)}
        self.imu = dict(observation)
        if observation.get("fault"):
            self.fault = observation["fault"]
        t, rate = observation.get("gyro_at"), observation.get("body_yaw_rate_rps")
        if (
            not isinstance(t, (int, float))
            or not math.isfinite(t)
            or not isinstance(rate, (int, float))
            or not math.isfinite(rate)
            or not 0 <= now - t < self.config["imu"]["timeout_s"]
        ):
            return
        if self.course_heading and self.fault:
            return
        if self.last_gyro_at is not None and t <= self.last_gyro_at:
            return
        if not self.initialized:
            if not (self.position_ready(t) and self.heading_ready(t)):
                return
            self.initialized = True
            self.last_map_rotation = wrap(observation["body_yaw_enu_rad"] - self.yaw)
            self.last_gyro_at, self.last_rate = t, rate
        else:
            dt = t - self.last_gyro_at
            if self.course_heading and dt > 0.5:
                self.fault = "gyro_gap_reinitialize_required"
                return
            if dt > self.config["imu"]["timeout_s"]:
                # Sensor gap: rate continuity is lost, but a permanent fault would
                # strand the robot until a restart. Drop the integrated reference
                # and re-anchor from the measured absolute heading on the next
                # sample; position/receiver ground velocity stay untouched.
                self.initialized = False
                self.last_gyro_at = None
                self.last_velocity = None
                self.gap_recoveries += 1
                return
            self.yaw = wrap(self.yaw + 0.5 * (self.last_rate + rate) * dt)
        dt = t - self.last_gyro_at
        self.last_gyro_at, self.last_rate = t, rate
        if not self.position_ready(t):
            self.last_velocity = None
            return
        if self.course_heading:
            self.correct_course(t, rate)
            absolute_yaw = wrap(self.yaw + self.last_map_rotation)
        elif self.heading_ready(t):
            # Pair angle and gyro by receive time; bound the short extrapolation.
            skew = t - observation["angle_at"]
            if abs(skew) > self.config["imu"]["timeout_s"]:
                return
            absolute_yaw = wrap(observation["body_yaw_enu_rad"] + rate * skew)
            expected = wrap(self.yaw + self.last_map_rotation)
            limit = max(
                0.35, 3 * math.radians(self.config["imu"]["yaw_std_deg"] or 1.0)
            )
            if (
                self.output is not None
                and abs(wrap(absolute_yaw - expected)) > limit
            ):
                self.fault = (
                    "imu_heading_jump; inspect magnetic interference and restart"
                )
                return
            self.last_map_rotation = wrap(absolute_yaw - self.yaw)
        else:
            # Keep measured velocity/rate feedback for stopping, never global readiness.
            absolute_yaw = wrap(self.yaw + self.last_map_rotation)
        ax, ay = self.config["antenna_xy_m"]
        direct_rtk = self.config["estimator_mode"] == "rtk"
        if direct_rtk:
            ax, ay = 0.0, 0.0
        arm_x, arm_y = rotate(ax, ay, absolute_yaw)
        ve, vn = self.antenna_velocity
        vx, vy = rotate(ve + rate * arm_y, vn - rate * arm_x, -absolute_yaw)
        local_velocity = rotate(vx, vy, self.yaw)
        if dt > 0:
            old = self.last_velocity or local_velocity
            self.x += 0.5 * (old[0] + local_velocity[0]) * dt
            self.y += 0.5 * (old[1] + local_velocity[1]) * dt
        self.last_velocity = local_velocity
        # Direct RTK reports the antenna fix without inertial position fusion,
        # lever-arm compensation, or extrapolation between GNSS epochs.
        prediction = 0.0 if direct_rtk else t - self.fix_at
        gx = (
            self.position[0]
            + ve * prediction
            - arm_x
            + self.config["map_offset_xy_m"][0]
        )
        gy = (
            self.position[1]
            + vn * prediction
            - arm_y
            + self.config["map_offset_xy_m"][1]
        )
        self.output = {
            "stamp": t,
            "odom_pose": {"x": self.x, "y": self.y, "yaw": self.yaw},
            "map_pose": {"x": gx, "y": gy, "yaw": absolute_yaw},
            "twist": {"linear_x": vx, "linear_y": vy, "angular_z": rate},
            "prediction_s": prediction,
            "velocity_accuracy_mps": self.fix["speed_accuracy_mps"],
        }
        self.reason = None

    def feedback_ready(self, now):
        return bool(
            not self.fault
            and self.output
            and self.position_ready(now)
            and (not self.course_heading or self.heading_ready(now))
            and 0 <= now - self.output["stamp"] < self.config["imu"]["timeout_s"]
        )

    def ready(self, now):
        return bool(
            self.feedback_ready(now)
            and self.heading_ready(now)
            and self.config["calibrated"]
            and self.config["antenna_offset_confirmed"]
            and self.config["feedback_confirmed"]
            and self.stable_since is not None
            and now - self.stable_since >= self.config["gnss_stable_s"]
        )

    def sample(self, now):
        return self.output if self.feedback_ready(now) else None
