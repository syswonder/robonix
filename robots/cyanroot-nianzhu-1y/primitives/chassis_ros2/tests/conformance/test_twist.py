"""Section 6: twist_in."""

import pytest

from support import EPS, close

STOP = (0.0, 0.0, 0.0)


def test_t1_only_linear_x_and_angular_z_used(chassis):
    chassis.twist(linear_x=0.1, linear_y=0.5, linear_z=0.5, angular_x=1.0,
                  angular_y=1.0, angular_z=0.1)
    assert chassis.last_velocity() == (0.1, 0.0, 0.1)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_t2_non_finite_component_treated_as_zero(chassis, bad):
    chassis.twist(linear_x=bad, angular_z=0.1)
    assert chassis.last_velocity() == (0.0, 0.0, 0.1)
    chassis.twist(linear_x=0.1, angular_z=bad)
    assert chassis.last_velocity() == (0.1, 0.0, 0.0)


def test_t3_clamped(chassis):
    cfg = chassis.config()
    chassis.twist(linear_x=5.0, angular_z=-5.0)
    vx, vy, wz = chassis.last_velocity()
    assert close(vx, cfg["max_linear_mps"]) and close(wz, -cfg["max_angular_rps"])
    assert vy == 0.0


def test_t4_dropped_when_not_active(chassis):
    chassis.deactivate()
    count = len(chassis.velocity_log())
    chassis.twist(linear_x=0.1)
    assert len(chassis.velocity_log()) == count


def test_t4_dropped_when_estop_engaged(chassis):
    chassis.fake_set(estop=True)
    chassis.twist(linear_x=0.1)
    assert chassis.velocity_log() == []


def test_t4_dropped_while_navigating(chassis):
    chassis.navigate(1.0, 0.0, 0.0)
    count = len(chassis.velocity_log())
    chassis.twist(linear_x=0.1)
    chassis.twist()
    assert len(chassis.velocity_log()) == count
    assert chassis.nav_status()["state"] == "navigating"


def test_t5_sent_at_once_and_zero_ends_control(chassis):
    chassis.twist(linear_x=0.1, angular_z=0.2)
    assert chassis.last_velocity() == (0.1, 0.0, 0.2)
    calls = chassis.fake_state()["stop_calls"]
    chassis.twist()
    assert chassis.last_velocity() == STOP
    assert chassis.fake_state()["stop_calls"] == calls + 1
    chassis.advance(2.0)
    assert chassis.fake_state()["stop_calls"] == calls + 1


def test_t6_watchdog_stops_once(chassis):
    cfg = chassis.config()
    timeout, period = cfg["twist_timeout_sec"], cfg["control_period_sec"]
    chassis.twist(linear_x=0.1)
    calls = chassis.fake_state()["stop_calls"]
    chassis.advance(timeout - period)
    assert chassis.last_velocity() == (0.1, 0.0, 0.0)
    chassis.advance(2 * period + EPS)
    assert chassis.last_velocity() == STOP
    assert chassis.fake_state()["stop_calls"] == calls + 1
    chassis.advance(2.0)
    assert chassis.fake_state()["stop_calls"] == calls + 1


def test_t6_each_message_restarts_the_timer(chassis):
    timeout = chassis.config()["twist_timeout_sec"]
    chassis.twist(linear_x=0.1)
    for _ in range(4):
        chassis.advance(timeout * 0.6)
        chassis.twist(linear_x=0.1)
    chassis.advance(timeout * 0.6)
    assert chassis.last_velocity() == (0.1, 0.0, 0.0)
