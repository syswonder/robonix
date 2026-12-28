"""Section 5: move."""

import math

import pytest

from support import EPS, close, entries_after, moving, wrap_angle

STOP = (0.0, 0.0, 0.0)


def limits(chassis):
    cfg = chassis.config()
    return cfg["max_linear_mps"], cfg["max_angular_rps"], cfg["control_period_sec"]


# M1 -------------------------------------------------------------------------


def test_m1_forward_wins_and_lists_ignored_fields(chassis):
    reply = chassis.move(forward_m=0.1, rotate_deg=30.0, linear_x=0.1, duration_sec=2.0)
    assert reply["mode"] == "forward"
    assert reply["ignored"] == ["linear_x", "duration_sec", "rotate_deg"]
    assert reply["ok"] is True and reply["status"] == "completed"


def test_m1_rotate_beats_velocity(chassis):
    reply = chassis.move(rotate_deg=10.0, angular_z=0.1)
    assert reply["mode"] == "rotate"
    assert reply["ignored"] == ["angular_z"]


def test_m1_velocity_mode(chassis):
    reply = chassis.move(linear_x=0.1, duration_sec=0.5)
    assert reply["mode"] == "velocity"
    assert reply["ignored"] == []


def test_m1_all_zero_is_a_stop_request(chassis):
    assert chassis.move()["mode"] == "stop"
    reply = chassis.move(duration_sec=3.0)
    assert reply["mode"] == "stop"
    assert reply["ignored"] == ["duration_sec"]


# M2 -------------------------------------------------------------------------


@pytest.mark.parametrize(
    "fields",
    [
        {"forward_m": float("nan")},
        {"linear_x": float("inf")},
        {"rotate_deg": 10.0, "duration_sec": float("nan")},
        {"forward_m": 0.1, "duration_sec": -1.0},
        {"linear_x": 0.1, "linear_y": 0.1},
        {"linear_x": 0.1, "linear_z": 0.1},
        {"angular_z": 0.1, "angular_x": 0.1},
        {"angular_z": 0.1, "angular_y": 0.1},
    ],
)
def test_m2_invalid_fields_rejected_without_motion(chassis, fields):
    reply = chassis.move(**fields)
    assert reply["status"] == "rejected" and reply["ok"] is False
    assert reply["detail"]
    assert chassis.velocity_log() == []


def test_m2_limits_on_distance_angle_duration(chassis):
    cfg = chassis.config()
    assert chassis.move(forward_m=cfg["max_forward_m"] + 0.01)["status"] == "rejected"
    assert chassis.move(forward_m=-cfg["max_forward_m"] - 0.01)["status"] == "rejected"
    assert chassis.move(rotate_deg=cfg["max_rotate_deg"] + 1.0)["status"] == "rejected"
    over = cfg["max_move_duration_sec"] + 0.5
    assert chassis.move(linear_x=0.1, duration_sec=over)["status"] == "rejected"
    assert chassis.velocity_log() == []
    assert chassis.move(forward_m=cfg["max_forward_m"])["status"] == "completed"


def test_m2_rejected_call_does_not_preempt(chassis):
    inner = []
    chassis.schedule(0.3, lambda: inner.append(chassis.move(forward_m=99.0)))
    reply = chassis.move(linear_x=0.1, duration_sec=1.0)
    assert inner[0]["status"] == "rejected"
    assert reply["status"] == "completed"


# M3 -------------------------------------------------------------------------


def test_m3_rejected_when_not_active(chassis):
    chassis.deactivate()
    assert chassis.move(forward_m=0.1)["status"] == "rejected"


def test_m3_rejected_when_estop_engaged(chassis):
    chassis.fake_set(estop=True)
    reply = chassis.move(rotate_deg=10.0)
    assert reply["status"] == "rejected"
    assert not [e for e in chassis.velocity_log() if moving(e[1:])]


def test_m3_rejected_while_navigating(chassis):
    assert chassis.navigate(1.0, 0.0, 0.0)["accepted"] is True
    reply = chassis.move(forward_m=0.1)
    assert reply["status"] == "rejected"
    assert "navigat" in reply["detail"].lower()


# M4 -------------------------------------------------------------------------


@pytest.mark.parametrize("distance", [0.5, -0.3])
def test_m4_forward_speed_duration_and_distance(chassis, distance):
    vmax, _, period = limits(chassis)
    start = chassis.odom()
    reply = chassis.move(forward_m=distance)
    duration = abs(distance) / vmax
    assert close(reply["applied"]["linear_x"], math.copysign(vmax, distance))
    assert close(reply["applied"]["angular_z"], 0.0)
    assert close(reply["applied"]["duration_sec"], duration)
    assert close(reply["elapsed_sec"], duration, period + EPS)
    end = chassis.odom()
    travelled = math.hypot(end["x"] - start["x"], end["y"] - start["y"])
    assert close(travelled, abs(distance), vmax * period + 1e-3)
    assert math.copysign(1.0, end["x"] - start["x"]) == math.copysign(1.0, distance)


@pytest.mark.parametrize("degrees", [90.0, -45.0])
def test_m4_rotate_speed_and_angle(chassis, degrees):
    _, wmax, period = limits(chassis)
    start = chassis.odom()["yaw"]
    reply = chassis.move(rotate_deg=degrees)
    assert close(reply["applied"]["angular_z"], math.copysign(wmax, degrees))
    assert close(reply["applied"]["duration_sec"], math.radians(abs(degrees)) / wmax)
    turned = wrap_angle(chassis.odom()["yaw"] - start)
    assert close(turned, math.radians(degrees), wmax * period + 1e-3)


def test_m4_velocity_clamped_to_caps(chassis):
    vmax, wmax, _ = limits(chassis)
    reply = chassis.move(linear_x=1.0, angular_z=-1.0, duration_sec=0.5)
    assert reply["clamped"] is True
    assert close(reply["applied"]["linear_x"], vmax)
    assert close(reply["applied"]["angular_z"], -wmax)
    for _, vx, vy, wz in chassis.velocity_log():
        assert abs(vx) <= vmax + EPS and abs(wz) <= wmax + EPS and vy == 0.0


def test_m4_velocity_within_caps_not_clamped_and_default_duration(chassis):
    reply = chassis.move(linear_x=0.05)
    default = chassis.config()["default_move_duration_sec"]
    assert reply["clamped"] is False
    assert close(reply["applied"]["duration_sec"], default)
    assert close(reply["applied"]["linear_x"], 0.05)


# M5 -------------------------------------------------------------------------


def test_m5_velocity_resent_every_period_then_stop(chassis):
    _, _, period = limits(chassis)
    t0 = chassis.now()
    reply = chassis.move(linear_x=0.1, duration_sec=1.0)
    log = chassis.velocity_log()
    sends = [e for e in log if moving(e[1:])]
    assert len(sends) >= round(1.0 / period) - 1
    times = [e[0] for e in sends]
    assert all(b - a <= period + EPS for a, b in zip(times, times[1:]))
    assert times[0] - t0 <= EPS
    assert log[-1][1:] == STOP
    assert chassis.last_velocity() == STOP
    assert reply["status"] == "completed" and reply["ok"] is True


def test_m5_move_ends_twist_control(chassis):
    chassis.twist(linear_x=0.1)
    assert chassis.move(rotate_deg=10.0)["status"] == "completed"
    count = len(chassis.velocity_log())
    chassis.advance(1.0)
    assert not [e for e in entries_after(chassis, count) if moving(e[1:])]
    assert chassis.last_velocity() == STOP


# M6 -------------------------------------------------------------------------


def test_m6_preempted_by_newer_move(chassis):
    inner = []
    chassis.schedule(0.5, lambda: inner.append(chassis.move(rotate_deg=5.0)))
    reply = chassis.move(linear_x=0.1, duration_sec=2.0)
    assert reply["status"] == "preempted" and reply["ok"] is False
    assert inner[0]["status"] == "completed"
    log = chassis.velocity_log()
    assert log[-1][1:] == STOP and moving(log[-2][1:]), "outer move sent an extra stop"


def test_m6_preempted_by_twist_without_stop(chassis):
    chassis.schedule(0.5, lambda: chassis.twist(linear_x=0.05))
    reply = chassis.move(linear_x=0.1, duration_sec=2.0)
    assert reply["status"] == "preempted"
    assert close(reply["elapsed_sec"], 0.5, limits(chassis)[2] + EPS)
    assert chassis.last_velocity() == (0.05, 0.0, 0.0)


def test_m6_preempted_by_navigate(chassis):
    chassis.schedule(0.5, lambda: chassis.navigate(1.0, 0.0, 0.0))
    assert chassis.move(linear_x=0.1, duration_sec=2.0)["status"] == "preempted"


@pytest.mark.parametrize("cause", ["stop", "deactivate", "shutdown", "estop"])
def test_m6_stopped(chassis, cause):
    actions = {
        "stop": lambda: chassis.move(),
        "deactivate": chassis.deactivate,
        "shutdown": chassis.shutdown,
        "estop": lambda: chassis.fake_set(estop=True),
    }
    chassis.schedule(0.5, actions[cause])
    reply = chassis.move(linear_x=0.1, duration_sec=2.0)
    assert reply["status"] == "stopped" and reply["ok"] is False
    assert reply["elapsed_sec"] <= 0.5 + limits(chassis)[2] + EPS
    assert chassis.last_velocity() == STOP


def test_m6_failed_on_backend_error(chassis):
    chassis.schedule(0.5, lambda: chassis.fake_set(connected=False))
    reply = chassis.move(linear_x=0.1, duration_sec=2.0)
    assert reply["status"] == "failed" and reply["ok"] is False
    assert reply["detail"]


# M7 -------------------------------------------------------------------------


def test_m7_stop_accepted_before_init(bare_chassis):
    reply = bare_chassis.move()
    assert reply == {**reply, "ok": True, "status": "stopped", "mode": "stop"}


def test_m7_stop_never_rejected(chassis):
    reply = chassis.move()
    assert reply == {**reply, "ok": True, "status": "stopped", "mode": "stop"}
    chassis.fake_set(estop=True)
    assert chassis.move()["ok"] is True
    chassis.deactivate()
    assert chassis.move()["ok"] is True


def test_m7_stop_sends_stop_and_cancels_navigation(chassis):
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    calls = chassis.fake_state()["stop_calls"]
    assert chassis.move()["ok"] is True
    assert chassis.fake_state()["stop_calls"] == calls + 1
    assert chassis.nav_status(run)["state"] == "cancelled"
    assert chassis.fake_state()["nav_goal"] is None


def test_m7_stop_ends_twist_control(chassis):
    chassis.twist(linear_x=0.1)
    chassis.move()
    assert chassis.last_velocity() == STOP
    calls = chassis.fake_state()["stop_calls"]
    chassis.advance(1.0)
    assert chassis.fake_state()["stop_calls"] == calls
