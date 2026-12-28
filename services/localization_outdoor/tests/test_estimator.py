import math

import pytest
from localization_outdoor.inputs import Inputs
from test_inputs import config, feed, header


@pytest.mark.parametrize('yaw', [0., math.pi/2, math.pi])
def test_direct_rtk_position_has_no_heading_compensation_or_extrapolation(yaw):
    c = config()
    c.update(estimator_mode='rtk', antenna_xy_m=[-.11, 0.])
    data = Inputs(c)
    feed(data, 10., speed=1.)
    feed(data, 10.2, '120000.20', speed=1.)
    e = data.engine
    e.output = None
    e.update_imu({'ready':True, 'body_yaw_enu_rad':yaw,
                  'body_yaw_rate_rps':0., 'angle_at':10.21,
                  'gyro_at':10.21}, 10.21)
    assert e.output['map_pose']['yaw'] == pytest.approx(yaw)
    assert e.output['map_pose']['x'] == pytest.approx(0.)
    assert e.output['map_pose']['y'] == pytest.approx(0.)
    assert e.output['prediction_s'] == 0.


@pytest.mark.parametrize('accuracy', [.128, 1., 10.])
def test_receiver_speed_uncertainty_is_not_a_readiness_threshold(accuracy):
    c = config()
    c['gnss_speed_accuracy_mps'] = .01  # Old deployment keys cannot re-enable it.
    data = Inputs(c)
    feed(data, 10., receiver_accuracy=accuracy)
    feed(data, 10.2, receiver_accuracy=accuracy)
    assert data.engine.ready(10.2)
    assert data.engine.sample(10.2)['velocity_accuracy_mps'] == accuracy


def test_receiver_velocity_integration_is_not_position_differencing():
    data = Inputs(config())
    feed(data, 10.0)
    # Hold GNSS position but provide measured eastward speed.
    for i in range(1, 6):
        t = round(10 + i * 0.1, 9)
        feed(data, t, f"120000.{i * 10:02d}", speed=1.0)
    assert data.engine.antenna_velocity == (1.0, 0.0)
    # The local path advances from receiver velocity, not GNSS finite differences.
    assert data.engine.output["odom_pose"]["x"] > 0.1


def test_day_rollover_and_frozen_status_do_not_make_new_epochs():
    data = Inputs(config())
    feed(data, 10.0, epoch_ms=86_399_990)
    feed(data, 10.1, epoch_ms=86_400_010)
    assert data.engine.last_tow == 86_400_010 and data.engine.fault is None
    before = data.engine.fix_at
    data.step(10.2)
    assert data.engine.fix_at == before
    data.step(13.2)
    assert not data.engine.ready(13.2)


def test_exact_stamp_association_rejects_mixed_messages():
    data = Inputs(config())
    feed(data, 10.0)
    data.values["rtk_status"][0].velocity_stamp = header(99.).stamp
    data.step(10.1)
    assert data.reason == "gnss_stream_stale" and not data.engine.feedback_ready(10.1)


def test_independent_ros_angle_and_gyro_receive_stamps_can_initialize():
    data = Inputs(config())
    feed(data, 10.0)
    engine = data.engine
    engine.initialized = False
    engine.last_gyro_at = None
    observation = {
        "ready": True,
        "body_yaw_enu_rad": 0.0,
        "body_yaw_rate_rps": 0.0,
        "angle_at": 10.001,
        "gyro_at": 10.0,
    }
    engine.update_imu(observation, 10.002)
    assert engine.initialized and engine.feedback_ready(10.002)


def test_legacy_course_uses_compass_only_at_initialization():
    c = config()
    c["imu"]["course_heading"] = True
    data = Inputs(c)
    feed(data, 10.0)
    feed(data, 10.2, "120000.20")
    engine = data.engine
    observation = dict(
        ready=True, angle_at=10.3, gyro_at=10.3,
        body_yaw_enu_rad=2.0, body_yaw_rate_rps=0.2,
    )
    engine.update_imu(observation, 10.3)
    assert engine.ready(10.3)
    assert engine.sample(10.3)["map_pose"]["yaw"] == pytest.approx(0.01)
    engine.update_imu(dict(gyro_at=10.4, body_yaw_rate_rps=0.2), 10.4)
    assert engine.ready(10.4)
    assert engine.sample(10.4)["odom_pose"]["yaw"] == pytest.approx(0.03)
    engine.update_imu({**observation, "gyro_at": 11.0, "angle_at": 11.0}, 11.0)
    assert engine.fault == "gyro_gap_reinitialize_required"
    assert engine.sample(11.0) is None


def test_legacy_course_aiding_requires_continuous_fix_and_a_new_epoch():
    c = config()
    c["imu"]["course_heading"] = True
    data = Inputs(c)
    feed(data, 10.0)
    engine = data.engine
    original = dict(engine.fix)

    def update(tick, fixed, *, new_fix=True):
        now = 10 + tick / 10
        if new_fix:
            engine.update_fix(
                dict(original, tow_ms=original["tow_ms"]+tick*100,
                     fixed=fixed, float=not fixed, gga_quality=4 if fixed else 5,
                     vel_e_mps=1.0, vel_n_mps=0.4, speed_accuracy_mps=0.03),
                now,
            )
        engine.update_imu(dict(gyro_at=now, body_yaw_rate_rps=0.0), now)

    for tick in range(1, 6):
        update(tick, True)
    update(6, False)
    for tick in range(7, 17):
        update(tick, True)
    assert engine.yaw == pytest.approx(0.0)
    update(17, True)
    corrected = engine.yaw
    assert 0.0 < corrected <= math.radians(3.0)*0.1 + 1e-12
    update(18, True, new_fix=False)
    assert engine.yaw == pytest.approx(corrected)
