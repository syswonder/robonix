# SPDX-License-Identifier: MulanPSL-2.0
import json
from pathlib import Path

import pytest
from pgi_hand.motion import MotionRejected

from dh_pgi.config import Installation
from dh_pgi.hardware import Hardware


@pytest.mark.parametrize("key,value", [
    ("serial_port", "relative"), ("operation_dir", "."), ("calibration_config", ""),
    ("enable_opening", "true"), ("motion_enabled", 1), ("require_task_owner", "false")])
def test_invalid_configuration(settings, key, value):
    with pytest.raises(ValueError):
        Installation({**settings, key: value})


@pytest.mark.parametrize("key,value", [("motion_enabled", 0.0384), ("enable_opening", 0.0416)])
def test_both_switches_default_to_off(settings, port, key, value):
    settings.pop(key)
    device = Hardware()
    device.initialize(settings)
    device.activate()
    with pytest.raises((ValueError, MotionRejected)):
        device.move(value)
    assert not port.targets
    device.deactivate()


@pytest.mark.parametrize("key,value", [
    ("force_setpoint_percent", 19), ("force_setpoint_percent", 101),
    ("speed_setpoint_percent", True), ("speed_setpoint_percent", 0), ("speed_setpoint_percent", 101),
    ("slave_id", 0), ("slave_id", 248), ("slave_id", 1.0),
    ("baudrate", 12345), ("baudrate", 9600.0),
    ("min_opening_width_m", -0.001), ("min_opening_width_m", .080),
    ("max_opening_width_m", .081), ("max_opening_width_m", float("nan")),
    ("max_opening_width_m", .0001), ("min_opening_width_m", False),
])
def test_invalid_independent_settings(settings, key, value):
    Path(settings["calibration_config"]).write_text('{"motion_enabled": true}')
    with pytest.raises(ValueError):
        Installation({**settings, key: value})


def test_shared_pgi_parameters_are_bound_to_installation(settings):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    settings.update(require_task_owner=True, slave_id=7, force_setpoint_percent=30)
    with pytest.raises(ValueError, match="agree"):
        Installation(settings)
    config["gripper"] = {"slave_id": 7, "force_setpoint_percent": 30, "max_opening_width_m": .07}
    path.write_text(json.dumps(config))
    device = Installation(settings)
    assert device.pgi.max_opening_width_m == .07
    config["gripper"]["max_opening_width_m"] = .08
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError, match="changed"):
        device.check_motion()


def test_installation_change_invalidates_permission(settings, pgi, port):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    config["motion"]["enabled"] = False
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError, match="changed"):
        pgi.move(0.0384)
    assert not port.targets
    with pytest.raises(ValueError, match="motion.enabled"):
        Installation(settings)


@pytest.mark.parametrize("invalid", [
    {}, {"motion_enabled": 1}, {"motion_enabled": False},
    {"motion_enabled": True, "motion": {"enabled": False}},
    {"motion": {"enabled": True}},
])
def test_incomplete_or_mixed_gripper_permissions_fail_closed(settings, invalid):
    Path(settings["calibration_config"]).write_text(json.dumps(invalid))
    with pytest.raises(ValueError):
        Installation(settings)


def test_managed_gripper_does_not_select_arm_speed(settings):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    config["motion"]["speed_mm_s"] = 20
    path.write_text(json.dumps(config))
    installation = Installation({**settings, "require_task_owner": True})
    installation.check_motion()
    config["motion"]["speed_mm_s"] = 50
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError, match="changed"):
        installation.check_motion()


@pytest.mark.parametrize("field,bad", [
    ("workspace_min_mm", [220, 0, 0]),
    ("workspace_max_mm", [630, 0, float("nan")]),
    ("flange_to_tcp_mm_deg", [1, 2]), ("flange_to_tcp_mm_deg", [True] * 6),
])
def test_shared_installation_still_checks_arm_limits(settings, field, bad):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    config["tcp" if field == "flange_to_tcp_mm_deg" else "motion"][field] = bad
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError):
        Installation(settings)


def test_gripper_only_file_cannot_authorize_managed_motion(settings):
    Path(settings["calibration_config"]).write_text('{"motion_enabled": true}')
    with pytest.raises(ValueError):
        Installation({**settings, "require_task_owner": True})


@pytest.mark.parametrize("limit", [0, -1, 1001, True, 3.5, "20", None])
def test_invalid_travel_limit(settings, limit):
    Path(settings["calibration_config"]).write_text(json.dumps({"motion_enabled": True, "max_travel_raw": limit}))
    with pytest.raises(ValueError, match="max_travel_raw"):
        Installation(settings)


def test_independent_permission_allows_unrelated_metadata(settings):
    Path(settings["calibration_config"]).write_text('{"motion_enabled": true, "label": "bench"}')
    installation = Installation(dict(settings, slave_id=7))
    installation.check_motion()
    assert installation.pgi.slave_id == 7 and installation.max_travel_raw == 20


@pytest.mark.parametrize("require_owner", [False, True])
def test_explicit_travel_uses_the_installation_even_if_owner_policy_changes(settings, require_owner):
    path = Path(settings["calibration_config"])
    config = json.loads(path.read_text())
    config["max_travel_raw"] = 120
    path.write_text(json.dumps(config))
    installation = Installation(dict(settings, require_task_owner=require_owner))
    assert installation.max_travel_raw == 120
    config["max_travel_raw"] = 121
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError, match="changed"):
        installation.check_motion()
