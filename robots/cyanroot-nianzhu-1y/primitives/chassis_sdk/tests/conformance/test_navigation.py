"""Sections 8 and 9: navigation and navigation speed."""

import math

import pytest

from support import close


def period(chassis):
    return chassis.config()["control_period_sec"]


def finish(chassis, success=True):
    chassis.fake_finish_navigation(success)
    chassis.advance(period(chassis))


# N1 -------------------------------------------------------------------------


@pytest.mark.parametrize(
    "args",
    [
        (1.0, 0.0, 0.0, "odom"),
        (float("nan"), 0.0, 0.0, "map"),
        (1.0, float("inf"), 0.0, "map"),
        (1.0, 0.0, float("nan"), "map"),
    ],
)
def test_n1_bad_goal_refused(chassis, args):
    reply = chassis.navigate(*args[:3], frame_id=args[3])
    assert reply["accepted"] is False and reply["detail"]
    assert chassis.fake_state()["nav_goal"] is None


def test_n1_empty_frame_means_map(chassis):
    assert chassis.navigate(1.0, 2.0, 0.5, frame_id="")["accepted"] is True


def test_n1_refused_when_inactive(bare_chassis):
    bare_chassis.init({})
    assert bare_chassis.navigate(1.0, 0.0, 0.0)["accepted"] is False


def test_n1_refused_when_estop_engaged(chassis):
    chassis.fake_set(estop=True)
    assert chassis.navigate(1.0, 0.0, 0.0)["accepted"] is False


def test_n1_v1_refused_without_speed_ceiling(chassis):
    chassis.fake_set(nav_max_mps=None)
    assert chassis.navigate(1.0, 0.0, 0.0)["accepted"] is False
    assert chassis.get_speed_limit()["available"] is False
    assert chassis.set_speed_limit(50.0, persist=True)["accepted"] is False
    assert chassis.adjust_speed("faster", persist=True)["accepted"] is False


# N2 -------------------------------------------------------------------------


def test_n2_accept_starts_backend_at_effective_speed(chassis):
    reply = chassis.navigate(1.0, 2.0, 0.5)
    assert reply["accepted"] is True and reply["run_id"]
    fake = chassis.fake_state()
    assert fake["nav_goal"] == (1.0, 2.0, 0.5)
    limit = chassis.get_speed_limit()
    assert close(fake["nav_speed_mps"], limit["effective_linear_speed_mps"])


def test_n2_new_goal_supersedes(chassis):
    first = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    second = chassis.navigate(2.0, 0.0, 0.0)["run_id"]
    assert first != second
    old = chassis.nav_status(first)
    assert old["state"] == "cancelled" and "superseded" in old["detail"]
    assert chassis.nav_status(second)["state"] == "navigating"
    assert chassis.fake_state()["nav_goal"] == (2.0, 0.0, 0.0)


def test_n2_navigate_ends_twist_control(chassis):
    chassis.twist(linear_x=0.1)
    chassis.navigate(1.0, 0.0, 0.0)
    calls = chassis.fake_state()["stop_calls"]
    chassis.advance(1.0)
    assert chassis.fake_state()["stop_calls"] == calls


# N3 -------------------------------------------------------------------------


@pytest.mark.parametrize("success, state", [(True, "success"), (False, "failed")])
def test_n3_backend_result_is_terminal(chassis, success, state):
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    finish(chassis, success)
    assert chassis.nav_status(run)["state"] == state
    assert chassis.nav_cancel(run)["accepted"] is False
    chassis.advance(1.0)
    assert chassis.nav_status(run)["state"] == state


# N4 -------------------------------------------------------------------------


def test_n4_status_lookup(chassis):
    assert chassis.nav_status() == {**chassis.nav_status(), "known": False, "state": ""}
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    assert chassis.nav_status()["state"] == "navigating"
    assert chassis.nav_status(run)["known"] is True
    unknown = chassis.nav_status(run + "-unknown")
    assert unknown["known"] is False and unknown["state"] == ""


# N5 -------------------------------------------------------------------------


def test_n5_cancel(chassis):
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    assert chassis.nav_cancel()["accepted"] is True
    assert chassis.nav_status(run)["state"] == "cancelled"
    assert chassis.fake_state()["nav_goal"] is None
    assert chassis.nav_cancel()["accepted"] is False
    assert chassis.nav_cancel("no-such-run")["accepted"] is False


# N6 / N7 --------------------------------------------------------------------


def test_n6_backend_error_fails_run(chassis):
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    chassis.fake_set(connected=False)
    chassis.advance(period(chassis))
    assert chassis.nav_status(run)["state"] == "failed"


@pytest.mark.parametrize("how", ["stop", "deactivate", "shutdown"])
def test_n7_stop_and_lifecycle_cancel_run(chassis, how):
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    {"stop": lambda: chassis.move(), "deactivate": chassis.deactivate,
     "shutdown": chassis.shutdown}[how]()
    assert chassis.nav_status(run)["state"] == "cancelled"


# V1 / V2 / V7 ----------------------------------------------------------------


def test_v2_v7_defaults(chassis):
    cfg = chassis.config()
    limit = chassis.get_speed_limit()
    assert limit["available"] is True
    assert limit["max_linear_speed_mps"] == 0.5  # fake chassis ceiling
    assert limit["default_percentage"] == cfg["nav_default_percentage"]
    assert limit["min_percentage"] == cfg["nav_min_percentage"]
    assert limit["step_percentage"] == cfg["nav_step_percentage"]
    assert limit["effective_percentage"] == cfg["nav_default_percentage"]
    assert close(limit["effective_linear_speed_mps"], 0.5 * cfg["nav_default_percentage"] / 100)
    assert limit["scope"] == "session" and limit["run_id"] == ""


def test_v1_configured_ceiling_wins(bare_chassis):
    bare_chassis.init({"nav_max_linear_mps": 0.4})
    bare_chassis.activate()
    assert bare_chassis.get_speed_limit()["max_linear_speed_mps"] == 0.4


# V3 -------------------------------------------------------------------------


@pytest.mark.parametrize("pct", [5.0, 100.5, float("nan"), 0.0, -10.0])
def test_v3_out_of_range_refused(chassis, pct):
    reply = chassis.set_speed_limit(pct, persist=True)
    assert reply["accepted"] is False and reply["changed"] is False
    assert chassis.get_speed_limit()["effective_percentage"] == 50.0


def test_v3_session_value(chassis):
    reply = chassis.set_speed_limit(70.0, run_id="ignored", persist=True)
    assert reply["accepted"] is True and reply["changed"] is True
    assert reply["scope"] == "session" and reply["effective_percentage"] == 70.0
    assert close(reply["effective_linear_speed_mps"], 0.35)
    assert chassis.get_speed_limit()["effective_percentage"] == 70.0


def test_v3_goal_value_needs_navigating_run(chassis):
    assert chassis.set_speed_limit(30.0)["accepted"] is False
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    reply = chassis.set_speed_limit(30.0)
    assert reply["accepted"] is True and reply["scope"] == "goal"
    assert reply["run_id"] == run and reply["effective_percentage"] == 30.0
    assert close(chassis.fake_state()["nav_speed_mps"], 0.15)
    finish(chassis)
    assert chassis.set_speed_limit(40.0, run_id=run)["accepted"] is False
    limit = chassis.get_speed_limit()
    assert limit["effective_percentage"] == 50.0 and limit["scope"] == "session"


# V4 / V5 --------------------------------------------------------------------


def test_v4_v5_adjust_session(chassis):
    reply = chassis.adjust_speed("faster", persist=True)
    assert reply["accepted"] is True and reply["changed"] is True
    assert reply["effective_percentage"] == 60.0 and reply["scope"] == "session"
    for _ in range(10):
        reply = chassis.adjust_speed("slower", persist=True)
    assert reply["effective_percentage"] == 10.0 and reply["changed"] is False
    assert chassis.adjust_speed("normal", persist=True)["effective_percentage"] == 50.0
    chassis.set_speed_limit(100.0, persist=True)
    reply = chassis.adjust_speed("faster", persist=True)
    assert reply["accepted"] is True and reply["changed"] is False
    assert reply["effective_percentage"] == 100.0


def test_v4_unknown_direction_refused(chassis):
    assert chassis.adjust_speed("sideways", persist=True)["accepted"] is False


def test_v4_goal_adjust_starts_from_session(chassis):
    chassis.set_speed_limit(70.0, persist=True)
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    reply = chassis.adjust_speed("slower")
    assert reply["scope"] == "goal" and reply["run_id"] == run
    assert reply["effective_percentage"] == 60.0
    assert chassis.adjust_speed("normal")["effective_percentage"] == 50.0
    assert chassis.adjust_speed("faster", run_id="no-such-run")["accepted"] is False


# V6 / V7 --------------------------------------------------------------------


def test_v6_speed_change_reaches_backend_during_run(chassis):
    chassis.navigate(1.0, 0.0, 0.0)
    chassis.set_speed_limit(80.0, persist=True)
    assert close(chassis.fake_state()["nav_speed_mps"], 0.4)
    chassis.set_speed_limit(20.0)
    assert close(chassis.fake_state()["nav_speed_mps"], 0.1)
    reply = chassis.set_speed_limit(90.0, persist=True)
    assert reply["changed"] is False
    assert close(chassis.fake_state()["nav_speed_mps"], 0.1)


def test_v7_reports_goal_scope_while_override_active(chassis):
    run = chassis.navigate(1.0, 0.0, 0.0)["run_id"]
    assert chassis.get_speed_limit()["scope"] == "session"
    assert chassis.get_speed_limit()["run_id"] == run
    chassis.set_speed_limit(30.0)
    limit = chassis.get_speed_limit()
    assert limit["scope"] == "goal" and limit["run_id"] == run
    assert math.isclose(limit["effective_linear_speed_mps"], 0.15)
