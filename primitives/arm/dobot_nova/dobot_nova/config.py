# SPDX-License-Identifier: MulanPSL-2.0
"""Check the installation before creating a controller connection."""
import math
from pathlib import Path

import numpy as np
import yaml
from handeye.capture import Stationarity
from handeye.workflow import ARRIVAL_LIMITS, MAX_MOVE_TIMEOUT_S, motion_speed_mm_s, tcp_transform
from robonix_device_guard import check_arm_installation, trusted_json


_SPEC = Path(__file__).resolve().parents[1] / "config.spec"
_PROPERTIES = yaml.safe_load(_SPEC.read_text())["properties"]


def _feedback_limits(robot):
    values = robot.get("stationarity", {})
    if not isinstance(values, dict):
        raise ValueError("Expected an object in robot.stationarity")
    # A shared installation can also contain calibration-only sampling windows.
    return {key: values[key] for key in _PROPERTIES["stationarity"]["properties"] if key in values}


def _vector(values, key):
    if (not isinstance(values, list) or len(values) != 6
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in values)):
        raise ValueError(f"{key} requires 6 finite numbers")
    return np.asarray(values, dtype=float)


class Installation:
    def __init__(self, settings):
        for key in ("calibration_config", "operation_dir"):
            path = settings.get(key)
            if not isinstance(path, str) or not Path(path).is_absolute():
                raise ValueError(f"{key} must be an absolute path")
        self.directory = settings["operation_dir"]
        if not Path(self.directory).is_dir():
            raise ValueError("Provide an existing operation directory")
        self.path = settings["calibration_config"]
        self.config, self.digest = trusted_json(self.path)
        self.motion_enabled = settings.get("motion_enabled", False)
        self.require_task_owner = settings.get("require_task_owner", True)
        if type(self.motion_enabled) is not bool or type(self.require_task_owner) is not bool:
            raise ValueError("motion_enabled and require_task_owner must be booleans")
        self._controller(settings)
        robot = self.config["robot"]
        robot["stationarity"] = _feedback_limits(robot)
        limits = Stationarity.from_robot(robot)
        speeds = _feedback_limits(settings)
        if speeds and Stationarity(**(robot["stationarity"] | speeds)) != limits:
            raise ValueError("Feedback speed limits must agree with robot.stationarity")
        check_arm_installation(self.config, motion_enabled=self.motion_enabled)
        self.offset = tcp_transform(self.config)
        if self.motion_enabled:
            self._motion(settings)
        self.lower = _vector(settings.get("joint_lower_rad", _PROPERTIES["joint_lower_rad"]["default"]),
                             "joint_lower_rad")
        self.upper = _vector(settings.get("joint_upper_rad", _PROPERTIES["joint_upper_rad"]["default"]),
                             "joint_upper_rad")
        if not np.all(self.lower < self.upper):
            raise ValueError("Every lower joint limit must be less than its upper limit")

    def _motion(self, settings):
        if self.config["tcp"].get("measured_and_verified") is not True:
            raise ValueError("Motion requires a measured TCP")
        motion = self.config["motion"]
        self.speed_mm_s = motion_speed_mm_s(motion.get("speed_mm_s"))
        if motion_speed_mm_s(settings.get("speed_mm_s", self.speed_mm_s)) != self.speed_mm_s:
            raise ValueError("speed_mm_s must agree with motion.speed_mm_s")
        timeout = settings.get("move_timeout_s", motion.get("timeout_s", 100))
        if type(timeout) not in (int, float) or not 2 <= timeout <= MAX_MOVE_TIMEOUT_S:
            raise ValueError(f"move_timeout_s must be 2 to {MAX_MOVE_TIMEOUT_S} seconds")
        self.move_timeout_s = timeout

    def _controller(self, settings):
        robot = self.config["robot"]
        if robot.get("sdk_path"):
            raise ValueError("Remove robot.sdk_path to use the pinned SDK")
        expected = settings.get("expected_robot_type", _PROPERTIES["expected_robot_type"]["default"])
        if type(expected) is not int or not 1 <= expected <= 255:
            raise ValueError("expected_robot_type must be an integer from 1 to 255")
        if robot.get("expected_robot_type", expected) != expected:
            raise ValueError("Controller type must agree with robot.expected_robot_type")
        robot["expected_robot_type"] = expected
        host = settings.get("host", "")
        if not isinstance(host, str) or (host and robot.get("host") not in (None, "", host)):
            raise ValueError("Controller host must agree with robot.host")
        robot["host"] = host or robot.get("host")
        if not isinstance(robot["host"], str) or not robot["host"].strip():
            raise ValueError("Configure a controller host")
        for key, default in (("port", 29999), ("feedback_port", 30004)):
            value = settings.get(key, robot.get(key, default))
            if type(value) is not int or not 1 <= value <= 65535 or robot.get(key, value) != value:
                raise ValueError(f"Invalid or conflicting controller {key}")
            robot[key] = value
        if robot["port"] == robot["feedback_port"]:
            raise ValueError("Use distinct Dashboard and feedback ports")
        for key, maximum in (("receive_timeout_s", 1), ("connect_timeout_s", 3),
                             ("feedback_timeout_s", 3), ("feedback_max_age_s", 1.5),
                             ("poll_interval_s", .1), *ARRIVAL_LIMITS.items()):
            value = robot.setdefault(key, .05 if key == "poll_interval_s" else maximum)
            if type(value) not in (int, float) or not 0 < value <= maximum:
                raise ValueError(f"{key} must be within (0, {maximum}]")

    def check_installation(self):
        if trusted_json(self.path)[1] != self.digest:
            raise ValueError("Installation changed. Reconfigure before sending a command")

    def check_joints(self, degrees):
        actual = np.deg2rad(_vector(degrees, "joints"))
        if np.any(actual < self.lower) or np.any(actual > self.upper):
            raise ValueError("Joint position outside configured limits")
