"""Sections 1, 3 and 4: contracts, lifecycle, errors, configuration."""

import math

import pytest
import yaml

from support import MANIFEST, spec_contracts, spec_defaults


def test_section1_manifest_declares_exactly_the_spec_contracts():
    manifest = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
    declared = [c["name"] for c in manifest.get("capabilities") or []]
    assert len(declared) == len(set(declared)), "duplicate capability"
    assert set(declared) == set(spec_contracts())
    assert not [c for c in declared if c.endswith("/driver")]


def test_section4_defaults_match_the_spec_table(chassis):
    effective = chassis.config()
    for key, default in spec_defaults().items():
        assert key in effective, key
        if isinstance(default, float):
            assert math.isclose(effective[key], default), key
        else:
            assert effective[key] == default, key


def test_l1_lifecycle_states(bare_chassis):
    c = bare_chassis
    assert c.state() == "registered"
    assert c.init({}) == {"ok": True, "state": "inactive", "error": ""}
    assert c.state() == "inactive"
    assert c.activate()["state"] == "active"
    assert c.state() == "active"
    assert c.deactivate()["state"] == "inactive"
    assert c.shutdown()["state"] == "terminated"
    assert c.state() == "terminated"


def test_l1_invalid_config_names_key_and_allows_retry(bare_chassis):
    reply = bare_chassis.init({"max_linear_mps": -1.0})
    assert reply["ok"] is False
    assert reply["state"] == "error"
    assert "max_linear_mps" in reply["error"]
    assert bare_chassis.state() == "registered"
    assert bare_chassis.init({})["ok"] is True


def test_l1_init_fails_when_backend_unreachable(bare_chassis):
    bare_chassis.fake_set(connected=False)
    reply = bare_chassis.init({})
    assert reply["ok"] is False
    assert bare_chassis.state() == "registered"


def test_l2_unknown_key_rejected(bare_chassis):
    reply = bare_chassis.init({"max_linear_mpss": 0.1})
    assert reply["ok"] is False
    assert "max_linear_mpss" in reply["error"]


@pytest.mark.parametrize(
    "overrides, key",
    [
        ({"max_angular_rps": 0.0}, "max_angular_rps"),
        ({"max_forward_m": float("nan")}, "max_forward_m"),
        ({"max_rotate_deg": -10.0}, "max_rotate_deg"),
        ({"twist_timeout_sec": float("inf")}, "twist_timeout_sec"),
        ({"control_period_sec": "fast"}, "control_period_sec"),
        ({"default_move_duration_sec": 20.0}, "default_move_duration_sec"),
        ({"nav_min_percentage": 60.0}, "nav_min_percentage"),
        ({"nav_default_percentage": 120.0}, "nav_default_percentage"),
        ({"nav_step_percentage": 0.0}, "nav_step_percentage"),
        ({"nav_max_linear_mps": 0.0}, "nav_max_linear_mps"),
        ({"scan_range_min_m": 30.0}, "scan_range_min_m"),
        ({"odom_frame": ""}, "odom_frame"),
    ],
)
def test_c1_invalid_values_rejected(bare_chassis, overrides, key):
    reply = bare_chassis.init(overrides)
    assert reply["ok"] is False
    assert key in reply["error"]


def test_c1_lowering_limits_is_accepted(bare_chassis):
    reply = bare_chassis.init({"max_linear_mps": 0.1, "nav_max_linear_mps": 0.3})
    assert reply["ok"] is True
    assert bare_chassis.config()["max_linear_mps"] == 0.1


def test_l3_inactive_refuses_commands_and_publishes_nothing(bare_chassis):
    c = bare_chassis
    c.init({})
    assert c.move(forward_m=0.1)["status"] == "rejected"
    c.twist(linear_x=0.1)
    assert c.velocity_log() == []
    assert c.navigate(1.0, 0.0, 0.0)["accepted"] is False
    assert c.save_map("a")["ok"] is False
    assert c.switch_mode("mapping")["ok"] is False
    for topic in (c.odom, c.scan, c.imu, c.map_pose, c.occupancy_grid):
        assert topic() is None
    assert c.get_speed_limit()["available"] is True
    assert c.nav_status()["known"] is False
    assert c.health_state()["readings"][0]["name"] == "battery"
    c.activate()
    assert c.odom() is not None


def test_l4_deactivate_ends_twist_and_navigation(chassis):
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    chassis.deactivate()
    assert chassis.nav_status(run)["state"] == "cancelled"
    assert chassis.last_velocity() == (0.0, 0.0, 0.0)
    chassis.activate()
    chassis.twist(linear_x=0.1)
    chassis.shutdown()
    assert chassis.last_velocity() == (0.0, 0.0, 0.0)


def test_l5_backend_errors_do_not_raise(chassis):
    chassis.fake_set(connected=False)
    assert chassis.move(forward_m=0.1)["status"] == "failed"
    assert chassis.navigate(1.0, 0.0, 0.0)["accepted"] is False
    assert chassis.save_map("a")["ok"] is False
    assert chassis.get_pose()["ok"] is False
    assert chassis.odom() is None
    assert chassis.scan() is None
    names = [r["name"] for r in chassis.health_state()["readings"]]
    assert "fault:backend_unavailable" in names
    chassis.advance(1.0)
    chassis.fake_set(connected=True)
    assert chassis.move(forward_m=0.1)["status"] == "completed"
