from pathlib import Path
import threading
from types import SimpleNamespace
import pytest
from outdoor_nav.configuration import validate
from outdoor_nav.core.tasks import TaskStore
from outdoor_nav.requests import submit

ROOT = Path(__file__).resolve().parents[1]


def cfg(**kw):
    return {"params_file": str(ROOT / "config/nav2_params.example.yml"), **kw}


def test_safe_configuration_and_no_manufacturer_odom():
    c = validate(cfg())
    assert c["velocity_output_topic"] == "/robonix/nomotion/outdoor_cmd_vel"
    assert not c["policy"]["motion_enabled"]
    for value in ("", "cmd_vel", "/bad//topic", "/bad/", None):
        with pytest.raises(ValueError):
            validate(cfg(velocity_output_topic=value))
    with pytest.raises(ValueError):
        validate(cfg(topic_remap={"odom": "/ODOM"}))
    with pytest.raises(ValueError):
        validate(cfg(policy={"max_speed_mps": float("nan")}))
    assert validate(cfg(policy={"max_speed_mps": 1.0}))["policy"]["max_speed_mps"] == 1.0
    policy = validate(cfg(policy={"max_speed_mps": 1.2, "max_angular_speed_rps": .6}))["policy"]
    assert (policy["max_speed_mps"], policy["max_angular_speed_rps"]) == (1.2, .6)
    assert policy["replan_hz"] == 1.0
    for key in ("replan_hz", "max_speed_mps", "max_angular_speed_rps"):
        for invalid in (0, -1, True, float("inf"), float("nan")):
            with pytest.raises(ValueError):
                validate(cfg(policy={key: invalid}))
    for policy in ({"flat_speed_mps": .5}, {"stairs_speed_mps": .5},
                   {"flat_lookahead_min_m": 21}, {"flat_cut_tolerance_m": -1}):
        with pytest.raises(ValueError):
            validate(cfg(policy=policy))


def node():
    return SimpleNamespace(
        tasks=TaskStore(),
        state_lock=threading.RLock(),
        config={"fixed_arrival_m": 3.0, "float_arrival_m": 3.0},
        status=lambda *_: {"ready": True, "localization_grade": "fixed"},
    )


def payload():
    return {
        "frame_id": "map",
        "goal": {"x": 10.0, "y": 0.0},
        "reference_path": [
            {"x": 0.0, "y": 0.0},
            {"x": 0.0, "y": 10.0},
            {"x": 10.0, "y": 10.0},
            {"x": 10.0, "y": 0.0},
        ],
        "request_id": "a" * 32,
    }


def test_exact_reference_and_idempotence_and_replacement():
    n = node()
    p = payload()
    a = submit(n, p)
    assert (
        a["reference_path"] == p["reference_path"] and a["arrival_tolerance_m"] == 3.0
    )
    assert submit(n, p)["task_id"] == a["task_id"] and len(n.tasks.tasks) == 1
    with pytest.raises(ValueError):
        submit(n, {**p, "arrival_tolerance_m": 0.5})
    b = submit(n, {**p, "request_id": "b" * 32})
    assert (
        b["state"] == "accepted"
        and n.tasks.snapshot(a["task_id"])["state"] == "canceling"
    )


@pytest.mark.parametrize(
    "change",
    [
        {"frame_id": "odom"},
        {"goal": {"x": 9.0, "y": 0.0}},
        {"reference_path": []},
        {"reference_path": [{"x": float("inf"), "y": 0}]},
        {"request_id": "bad"},
        {"arrival_tolerance_m": 0},
        {"arrival_tolerance_m": True},
        {"localization_grade": "differential"},
    ],
)
def test_invalid_reference(change):
    with pytest.raises(ValueError):
        submit(node(), {**payload(), **change})


def test_unready_cannot_replace_running_execution():
    n = node()
    a = submit(n, payload())
    n.status = lambda *_: {"ready": False, "localization_grade": None}
    assert submit(n, payload())["task_id"] == a["task_id"]
    with pytest.raises(ValueError):
        submit(n, {**payload(), "request_id": "b" * 32})
    assert n.tasks.snapshot(a["task_id"])["state"] == "accepted"


@pytest.mark.parametrize("reference_point", ["base_link", "gnss_antenna", None])
def test_configured_antenna_offset_accepts_explicit_position_reference(reference_point):
    n = node()
    origin = {"latitude": 30., "longitude": 120.}
    reference = {"frame_id": "map", "axes": "east_north", "origin_wgs84": origin,
                 "map_offset_xy_m": [0., 0.], "antenna_xy_m": [-.11, 0.],
                 "reference_point": reference_point, "map_id": "field", "version": "a"*16}
    n.status = lambda *_: {"ready": True, "localization_grade": "fixed",
                           "coordinate_reference": reference}
    p = {**payload(), "map_id": "field", "version": "a"*16, "origin_wgs84": origin}
    if reference_point in ("base_link", "gnss_antenna"):
        assert submit(n, p)["state"] == "accepted"
        assert reference["antenna_xy_m"] == [-.11, 0.]
    else:
        with pytest.raises(ValueError, match="coordinate references differ"):
            submit(n, p)
        assert not n.tasks.tasks

def test_record_configuration_defaults_and_bounds():
    c = validate(cfg())
    assert c["record"]["enabled"] is True and c["record"]["dir"] == "records"
    c = validate(cfg(record={"enabled": False, "state_hz": 5, "imu_enabled": False}))
    assert c["record"]["enabled"] is False and c["record"]["state_hz"] == 5
    assert c["record"]["imu_enabled"] is False
    for bad in (
        {"dir": "/tmp/records"},
        {"dir": "../records"},
        {"scan_hz": 0},
        {"flush_s": 10},
        {"max_run_mb": 4096, "max_total_mb": 8},
        {"imu_topic": "wit"},
        {"unknown_key": True},
    ):
        with pytest.raises(ValueError):
            validate(cfg(record=bad))
