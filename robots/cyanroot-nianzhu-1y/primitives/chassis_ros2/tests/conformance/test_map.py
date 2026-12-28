"""Section 10: map service."""

import json
import math
import re

import pytest

from support import close, wrap_angle

WRITES = {
    "load_map": lambda c: c.load_map("saved"),
    "switch_mode": lambda c: c.switch_mode("mapping"),
    "pose_estimate": lambda c: c.pose_estimate(0.0, 0.0, 0.0),
    "reset_map": lambda c: c.reset_map(),
}


def maps(chassis):
    reply = chassis.list_maps()
    assert reply["ok"] is True
    return json.loads(reply["maps_json"])


# P1 -------------------------------------------------------------------------


def test_p1_ids_are_sanitized(chassis):
    assert chassis.save_map("my map/1!")["map_id"] == "my_map_1_"
    long_id = "a" * 70
    reply = chassis.save_map(long_id)
    assert reply["ok"] is True and reply["map_id"] == "a" * 64
    assert chassis.save_map("")["ok"] is False
    reply = chassis.delete_map("my map/1!")
    assert reply["ok"] is True and reply["map_id"] == "my_map_1_"
    assert {m["map_id"] for m in maps(chassis)} == {"a" * 64}


# P2 / P3 --------------------------------------------------------------------


def test_p2_save_replaces_and_keeps_note(chassis):
    assert chassis.save_map("office", note="first")["ok"] is True
    assert chassis.save_map("office", note="second")["ok"] is True
    entries = maps(chassis)
    assert len(entries) == 1 and entries[0]["meta"] == {"note": "second"}


def test_p2_save_allowed_while_moving(chassis):
    seen = []
    chassis.schedule(0.2, lambda: seen.append(chassis.save_map("on_the_move")))
    chassis.move(linear_x=0.1, duration_sec=0.5)
    assert seen[0]["ok"] is True


def test_p3_listing_format(chassis):
    chassis.save_map("b")
    chassis.save_map("a", note="hello")
    entries = maps(chassis)
    assert [e["map_id"] for e in entries] == ["a", "b"]
    keys = {"map_id", "has_spatial_artifact", "spatial_ok", "artifact_size",
            "has_preview", "updated", "meta"}
    for entry in entries:
        assert set(entry) == keys
        assert entry["has_spatial_artifact"] is True and entry["spatial_ok"] is True
        assert isinstance(entry["artifact_size"], int) and entry["artifact_size"] > 0
        assert isinstance(entry["has_preview"], bool)
        assert re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ", entry["updated"])
    assert entries[0]["meta"] == {"note": "hello"}


def test_p3_empty_listing(chassis):
    assert maps(chassis) == []


# P4 -------------------------------------------------------------------------


def test_p4_delete(chassis):
    assert chassis.delete_map("ghost")["ok"] is False
    chassis.save_map("office")
    grid = chassis.occupancy_grid()
    reply = chassis.delete_map("office")
    assert reply["ok"] is True and reply["map_id"] == "office"
    assert maps(chassis) == []
    assert chassis.occupancy_grid() == grid


# P5 -------------------------------------------------------------------------


@pytest.mark.parametrize("name", sorted(WRITES))
def test_p5_refused_during_move(chassis, name):
    chassis.save_map("saved")
    seen = []
    chassis.schedule(0.2, lambda: seen.append(WRITES[name](chassis)))
    chassis.move(linear_x=0.1, duration_sec=0.5)
    assert seen[0]["ok"] is False and seen[0]["detail"]


@pytest.mark.parametrize("name", sorted(WRITES))
def test_p5_refused_under_twist_then_allowed(chassis, name):
    chassis.save_map("saved")
    chassis.twist(linear_x=0.1)
    assert WRITES[name](chassis)["ok"] is False
    chassis.twist()
    assert WRITES[name](chassis)["ok"] is True


@pytest.mark.parametrize("name", sorted(WRITES))
def test_p5_refused_while_navigating(chassis, name):
    chassis.save_map("saved")
    chassis.navigate(1.0, 0.0, 0.0)
    assert WRITES[name](chassis)["ok"] is False
    chassis.nav_cancel()
    assert WRITES[name](chassis)["ok"] is True


# P6 / P7 --------------------------------------------------------------------


def test_p6_load_restores_saved_map_mode_and_pose(chassis):
    grid = chassis.occupancy_grid()
    chassis.save_map("office")
    assert chassis.reset_map()["ok"] is True
    assert chassis.occupancy_grid()["data"] != grid["data"]
    chassis.switch_mode("mapping")
    reply = chassis.load_map("office", mode="", pose=(1.0, -2.0, 0.5))
    assert reply["ok"] is True
    assert chassis.occupancy_grid()["data"] == grid["data"]
    assert chassis.get_mode()["mode"] == "localization"
    assert chassis.fake_state()["map_mode"] == "localization"
    pose = chassis.get_pose()
    assert close(pose["x"], 1.0) and close(pose["y"], -2.0) and close(pose["theta"], 0.5)


def test_p6_load_mapping_mode(chassis):
    chassis.save_map("office")
    assert chassis.load_map("office", mode="mapping")["ok"] is True
    assert chassis.get_mode()["mode"] == "mapping"


def test_p6_load_refusals(chassis):
    chassis.save_map("office")
    assert chassis.load_map("office", mode="explore")["ok"] is False
    assert chassis.load_map("ghost")["ok"] is False
    assert chassis.get_mode()["mode"] == "localization"


def test_p7_switch_and_get_mode(chassis):
    assert chassis.get_mode() == {**chassis.get_mode(), "ok": True, "mode": "localization"}
    assert chassis.switch_mode("mapping")["ok"] is True
    assert chassis.get_mode()["mode"] == "mapping"
    assert chassis.fake_state()["map_mode"] == "mapping"
    assert chassis.switch_mode("explore")["ok"] is False
    assert chassis.get_mode()["mode"] == "mapping"


# P8 / P9 --------------------------------------------------------------------


def test_p8_pose_follows_motion_in_map_frame(chassis):
    start = chassis.get_pose()
    chassis.move(forward_m=0.5)
    pose = chassis.get_pose()
    assert pose["ok"] is True and pose["frame_id"] == chassis.config()["map_frame"]
    assert close(math.hypot(pose["x"] - start["x"], pose["y"] - start["y"]), 0.5, 0.02)
    topic = chassis.map_pose()
    assert topic["frame_id"] == pose["frame_id"]
    assert close(topic["x"], pose["x"]) and close(topic["theta"], pose["theta"])


def test_p9_pose_estimate(chassis):
    assert chassis.pose_estimate(2.0, 1.0, 4.0)["ok"] is True
    pose = chassis.get_pose()
    assert close(pose["x"], 2.0) and close(pose["y"], 1.0)
    assert -math.pi < pose["theta"] <= math.pi
    assert close(pose["theta"], wrap_angle(4.0))
    assert chassis.fake_state()["map_pose"][:2] == (2.0, 1.0)


@pytest.mark.parametrize(
    "args",
    [
        (float("nan"), 0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, float("inf"), 0.0, 0.0),
        (0.0, 0.0, 0.0, -0.1, 0.0),
        (0.0, 0.0, 0.0, 0.0, -0.1),
    ],
)
def test_p9_bad_estimate_refused(chassis, args):
    assert chassis.pose_estimate(*args[:3], cov_xy=args[3], cov_theta=args[4])["ok"] is False


# P10 / P11 / P12 ------------------------------------------------------------


def test_p10_reset_keeps_saved_maps(chassis):
    chassis.save_map("office")
    assert chassis.reset_map()["ok"] is True
    assert [m["map_id"] for m in maps(chassis)] == ["office"]
    assert set(chassis.occupancy_grid()["data"]) == {-1}


def test_p11_grid_shape(chassis):
    grid = chassis.occupancy_grid()
    assert grid["frame_id"] == chassis.config()["map_frame"]
    assert len(grid["data"]) == grid["width"] * grid["height"] > 0
    assert all(v == -1 or 0 <= v <= 100 for v in grid["data"])
    assert grid["resolution"] > 0
    assert any(v != -1 for v in grid["data"])


def test_p12_map_rpcs_need_active(bare_chassis):
    bare_chassis.init({})
    c = bare_chassis
    for reply in (c.save_map("a"), c.load_map("a"), c.list_maps(), c.delete_map("a"),
                  c.switch_mode("mapping"), c.get_mode(), c.get_pose(),
                  c.pose_estimate(0.0, 0.0, 0.0), c.reset_map()):
        assert reply["ok"] is False and reply["detail"]
