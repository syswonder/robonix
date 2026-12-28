import math
from types import SimpleNamespace as S
import pytest
from localization_outdoor.configuration import validate
from localization_outdoor.inputs import Inputs


def config():
    return validate(
        {
            "origin": {"latitude": 30.0, "longitude": 120.0},
            "calibrated": True,
            "antenna_offset_confirmed": True,
            "feedback_confirmed": True,
            "gnss_stable_s": 0.1,
            "velocity_accuracy_mps": 0.02,
            "velocity_accuracy_confirmed": True,
            "imu": {
                "base_from_imu_rotation": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                "mounting_confirmed": True,
                "reference_confirmed": True,
                "magnetic_declination_rad": 0.0,
                "yaw_std_deg": 1.0,
            },
        }
    )


def test_loaded_map_reference_validation():
    bound = {**config(), 'map_id':'beijing-v1', 'map_version':'a'*16,
             'require_map_reference':True, 'origin':{'latitude':39.9042,'longitude':116.4074}}
    assert validate(bound)['map_id'] == 'beijing-v1'
    for bad in ({'map_version':None}, {'map_id':'../map'}):
        with pytest.raises(ValueError):
            validate({**bound, **bad})


def header(now, frame="imu"):
    return S(
        stamp=S(sec=int(now), nanosec=round((now - int(now)) * 1e9)), frame_id=frame
    )


def feed(data, t, epoch="120000.00", speed=0.0, receiver_accuracy=None, *, epoch_ms=None):
    t = round(t, 9)
    fix = S(
        header=header(t, "gnss"),
        status=S(status=2),
        latitude=30.0,
        longitude=120.0,
        position_covariance_type=2,
        position_covariance=[0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.04],
    )
    if epoch_ms is None:
        epoch_ms = round(t * 1000) if receiver_accuracy is not None else round(
            (int(epoch[:2]) * 3600 + int(epoch[2:4]) * 60 + float(epoch[4:])) * 1000
        )
    rtk = S(
        header=header(t, "gnss"), STATE_RTK_FIXED=6, STATE_RTK_FLOAT=7, STATE_NO_FIX=2,
        state=6, QUALITY_UNKNOWN=-1, receiver_quality=-1, SATELLITES_UNKNOWN=65535,
        satellites=65535, hdop=math.nan, differential_age_s=math.nan, correction_age_s=math.nan,
        CORRECTION_UNKNOWN=0, CORRECTION_DISABLED=1, CORRECTION_DOWN=2, CORRECTION_UP=3,
        correction_state=3, corrections_fresh=True,
        COVARIANCE_SOURCE_RECEIVER=1, position_covariance_source=1,
        fix_age_s=0., measurement_age_s=0., velocity_age_s=0.,
        fix_stamp=fix.header.stamp, fix_stamp_valid=True,
        velocity_stamp=fix.header.stamp, velocity_stamp_valid=True, velocity_matches_fix=True,
        solution_epoch_ms=epoch_ms, solution_epoch_valid=True,
        speed_accuracy_mps=receiver_accuracy if receiver_accuracy is not None else math.nan,
    )
    velocity = S(header=header(t, "gnss_enu"), twist=S(linear=S(x=speed, y=0.0)))
    imu = S(
        header=header(t),
        orientation=S(x=0.0, y=0.0, z=0.0, w=1.0),
        orientation_covariance=[0.0] * 9,
    )
    gyro = S(header=header(t), vector=S(x=0.0, y=0.0, z=0.0))
    for role, msg in (
        ("gnss_fix", fix),
        ("rtk_status", rtk),
        ("gnss_velocity", velocity),
        ("imu", imu),
        ("gyro", gyro),
        ("imu_status", {"valid": True, "serial_connected": True}),
    ):
        data.put(role, msg, t, t)
    data.step(t)


def test_valid_inputs_create_pose_without_external_odom():
    d = Inputs(config())
    feed(d, 10.0)
    feed(d, 10.2, "120000.20")
    assert d.engine.ready(10.2)
    sample = d.engine.sample(10.2)
    assert (
        sample["map_pose"]["x"] == pytest.approx(0.0)
        and sample["twist"]["linear_x"] == 0.0
    )


def test_legacy_waits_for_matching_topics_without_resetting_valid_fix():
    d = Inputs(config())
    feed(d, 10.0)
    feed(d, 10.2, "120000.20")
    stable = d.engine.stable_since
    status = S(**vars(d.values["rtk_status"][0]))
    status.fix_stamp = header(10.4).stamp
    d.put("rtk_status", status, 10.21, 10.21)
    d.step(10.21)
    assert d.engine.ready(10.21)
    assert d.engine.stable_since == stable
    d.step(10.2 + d.config["sensor_timeout_s"] + .01)
    assert not d.engine.ready(10.2 + d.config["sensor_timeout_s"] + .01)


def test_no_uncertainty_invention_or_unverified_north():
    d = Inputs(config())
    feed(d, 10.0)
    d.values["gnss_fix"][0].position_covariance_type = 0
    d.step(10.1)
    assert not d.engine.ready(10.1) and "uncertainty_unknown" in d.reason
    c = config()
    c["velocity_accuracy_confirmed"] = False
    d = Inputs(c)
    feed(d, 10.0)
    assert not d.engine.ready(10.0) and "unverified" in d.reason
    c = config()
    c["imu"]["reference_confirmed"] = False
    d = Inputs(c)
    feed(d, 10.0)
    assert not d.engine.heading_ready(10.0)


def test_mixed_receiver_epochs_are_rejected_even_with_matching_ros_stamps():
    data = Inputs(config())
    feed(data, 10.0)
    feed(data, 10.2, "120000.20")
    assert data.engine.ready(10.2)
    data.values["rtk_status"][0].velocity_matches_fix = False
    data.step(10.21)
    assert data.reason == "gnss_quality_or_epoch_stale"
    assert not data.engine.ready(10.21)


def test_repeat_epochs_cannot_refresh_position_and_lost_angles_still_allow_measured_stop():
    c = config()
    c["imu"]["timeout_s"] = .5  # Exercise a configured short heading timeout.
    c["sensor_timeout_s"] = 1.
    d = Inputs(c)
    feed(d, 10.0)
    feed(d, 10.2, "120000.20")
    assert d.engine.ready(10.2)
    # New receiver velocity/gyro but no new attitude: stopping feedback continues.
    for i in range(1, 8):
        t = round(10.2 + i * 0.1, 9)
        old = d.values["imu"]
        feed(d, t, f"120000.{20 + i * 10:02d}")
        d.values["imu"] = old
        d.step(t)
    assert not d.engine.heading_ready(10.9)
    assert d.engine.feedback_ready(10.9)
    d.step(12.0)
    assert not d.engine.feedback_ready(12.0)


def test_bad_configuration_rejected():
    for change in (
        {"origin": None},
        {"velocity_accuracy_confirmed": True},
        {"imu": {"mounting_confirmed": True}},
        {"serial": {"port": "/dev/example"}},
    ):
        with pytest.raises(ValueError):
            validate({**{"origin": {"latitude": 30.0, "longitude": 120.0}}, **change})


def test_reported_pvt_accuracy_does_not_need_a_fabricated_deployment_bound():
    c=config();c['velocity_accuracy_confirmed']=False;c['velocity_accuracy_mps']=None
    d=Inputs(c)
    feed(d,10.,receiver_accuracy=.02)
    feed(d,10.2,receiver_accuracy=.02)
    assert d.engine.ready(10.2) and d.engine.fix['speed_accuracy_mps']==.02


def test_display_telemetry_uses_measured_accuracy_and_fresh_imu_angle():
    data = Inputs(config())
    feed(data, 10.)
    imu = data.values['imu'][0]
    imu.orientation.z, imu.orientation.w = math.sin(math.pi/4), math.cos(math.pi/4)
    assert data.imu_diagnostics(10.1)['yaw_deg'] == pytest.approx(90.)
    assert data.rtk_diagnostics(10.1)['horizontal_accuracy_m'] == pytest.approx(.1)
    imu.orientation_covariance[0] = -1
    assert data.imu_diagnostics(10.1)['yaw_deg'] is None
    data.values['gnss_fix'][0].position_covariance_type = 0
    assert data.rtk_diagnostics(10.1)['horizontal_accuracy_m'] is None
    assert data.imu_diagnostics(20.)['yaw_deg'] is None
    assert data.rtk_diagnostics(20.)['state'] == 'STALE'
