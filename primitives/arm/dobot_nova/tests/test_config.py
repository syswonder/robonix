# SPDX-License-Identifier: MulanPSL-2.0
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from dobot_nova.config import Installation
from dobot_nova.hardware import Hardware, flange_from_tcp, tcp_message_values
from handeye.capture import DEFAULT_STATIONARITY
from handeye.geometry import pose_to_transform


@pytest.mark.parametrize("key,value", [
    ("motion_enabled", "false"), ("require_task_owner", 0), ("host", "different.invalid"),
    ("port", -1), ("feedback_port", 29999), ("joint_lower_rad", [0] * 5),
    ("joint_upper_rad", [float("nan")] * 6), ("joint_lower_rad", [7] * 6),
    ("move_timeout_s", True), ("move_timeout_s", 301), ("move_timeout_s", "30"),
    ("operation_dir", "relative"),
    ("expected_robot_type", 0), ("expected_robot_type", True), ("expected_robot_type", 256),
    ("speed_mm_s", 20), ("speed_mm_s", 51), ("speed_mm_s", True), ("speed_mm_s", 1.5)])
def test_bad_settings(settings, controller, key, value):
    with pytest.raises(ValueError):
        Hardware().initialize({**settings, key: value})
    controller.Connect.assert_not_called()


@pytest.mark.parametrize("section,key,value", [
    ("robot", "expected_robot_type", 162), ("robot", "sdk_path", "./alternate"),
    ("robot", "receive_timeout_s", 2), ("robot", "feedback_max_age_s", 1.51),
    ("tcp", "measured_and_verified", False), ("tcp", "flange_to_tcp_mm_deg", [True] * 6),
    ("motion", "timeout_s", 1), ("motion", "timeout_s", True), ("motion", "timeout_s", 301),
    ("motion", "timeout_s", float("nan")), ("motion", "timeout_s", float("inf")),
    ("motion", "enabled", False), ("motion", "speed_mm_s", 51),
    ("motion", "speed_mm_s", 0), ("motion", "speed_mm_s", -1), ("motion", "speed_mm_s", True),
    ("motion", "speed_mm_s", 1.5), ("motion", "speed_mm_s", "20"),
    ("motion", "speed_mm_s", float("inf")), ("motion", "speed_mm_s", float("nan")),
    ("motion", "tcp_workspace_min_mm", [0, 0, 0]),
    ("motion", "tcp_workspace_max_mm", [500, 200, 200]),
    ("motion", "workspace_min_mm", [0, 1, 2]),
    ("motion", "workspace_max_mm", [True, 0, 620]),
    ("motion", "workspace_min_mm", [220, -90, float("inf")])])
def test_invalid_installation(settings, section, key, value):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    config[section][key] = value
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError):
        Installation(settings)


def test_driver_defaults_and_deployment_override(settings):
    installation = Installation(settings)
    assert installation.move_timeout_s == 100
    assert installation.config["robot"]["feedback_max_age_s"] == 1.5
    assert installation.config["robot"]["position_tolerance_mm"] == 1.
    assert installation.config["robot"]["orientation_tolerance_deg"] == 1.
    assert Installation({**settings, "move_timeout_s": 200}).move_timeout_s == 200


def test_deployment_cannot_replace_missing_speed_permission(settings):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    del config["motion"]["speed_mm_s"]
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError, match="speed_mm_s"):
        Installation({**settings, "speed_mm_s": 50})


def test_direct_installation_matches_joint_limits_in_spec(settings):
    spec = Path(__file__).resolve().parents[1] / "config.spec"
    properties = yaml.safe_load(spec.read_text())["properties"]
    installation = Installation(settings)
    defaults = {key: spec["default"] for key, spec in properties["stationarity"]["properties"].items()}
    assert defaults == {key: getattr(DEFAULT_STATIONARITY, key) for key in (
        "joint_speed_limit_deg_s", "linear_speed_limit_mm_s", "angular_speed_limit_raw")}
    assert installation.config["robot"]["expected_robot_type"] == properties["expected_robot_type"]["default"]
    np.testing.assert_array_equal(installation.lower, properties["joint_lower_rad"]["default"])
    np.testing.assert_array_equal(installation.upper, properties["joint_upper_rad"]["default"])


@pytest.mark.parametrize("bound,sign", [("lower", -1), ("upper", 1)])
def test_overridden_joint_limits_reject_out_of_range(settings, bound, sign):
    installation = Installation({**settings, f"joint_{bound}_rad": [sign * 0.5] * 6})
    installation.check_joints([sign * 28] * 6)
    with pytest.raises(ValueError, match="outside configured limits"):
        installation.check_joints([0, 0, sign * 29, 0, 0, 0])


def test_stationarity_is_local_and_checked_before_connect(settings, controller):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    config["robot"]["stationarity"] = {"min_duration_s": 1.2, "linear_speed_limit_mm_s": .08}
    path.write_text(json.dumps(config))
    arm = Hardware()
    with pytest.raises(ValueError, match="stationarity"):
        arm.initialize({**settings, "stationarity": asdict(DEFAULT_STATIONARITY)})
    controller.Connect.assert_not_called()
    assert Installation(settings).config["robot"]["stationarity"] == {"linear_speed_limit_mm_s": .08}
    arm.initialize({**settings, "stationarity": config["robot"]["stationarity"]})
    arm.activate()
    try:
        controller.packet.tcp_speed_actual.values[2] = .09
        controller.tick()
        assert not arm._robot.status()["stationary"]
        assert not arm._robot.capture_feedback()[0]["state"]["stationary"]
        assert DEFAULT_STATIONARITY.linear_speed_limit_mm_s == .1
    finally:
        controller.packet.tcp_speed_actual.values[2] = 0.
        controller.tick()
        arm.deactivate()


def test_calibration_windows_do_not_constrain_the_driver(settings):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    config["robot"]["stationarity"] = {"min_samples": 15, "min_duration_s": 1.4}
    path.write_text(json.dumps(config))
    legacy = {"min_samples": 10, "min_duration_s": 1., "stop_joint_position_limit_deg": .17}
    assert Installation(dict(settings, stationarity=legacy)).config["robot"]["stationarity"] == {}
    assert json.loads(path.read_text()) == config


def test_model_and_limits_can_be_supplied_together(settings):
    installation = Installation(dict(settings, expected_robot_type=162,
                                     joint_lower_rad=[-1.] * 6, joint_upper_rad=[1.] * 6))
    assert installation.config["robot"]["expected_robot_type"] == 162
    installation.check_joints([55] * 6)
    with pytest.raises(ValueError, match="outside configured limits"):
        installation.check_joints([58] * 6)


def test_measured_offset_includes_rotation():
    offset = pose_to_transform([25, 10, 130, 5, 10, 30])
    flange = [400, -20, 260, 180, 0, 0]
    position, quaternion = tcp_message_values(flange, offset)
    actual = flange_from_tcp(position, quaternion, offset)
    np.testing.assert_allclose(actual, pose_to_transform(flange), atol=1e-9)


def test_untrusted_settings_cannot_enable_motion(settings, controller):
    Path(settings["calibration_config"]).chmod(0o666)
    with pytest.raises(ValueError, match="trusted"):
        Hardware().initialize(settings)
    controller.Connect.assert_not_called()
