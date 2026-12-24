# SPDX-License-Identifier: MulanPSL-2.0
import math
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).parents[1] / "vendor"))
from g70_bridge.status import FixSample, ReceiverEpoch, VelocitySample, populate_status


def status_message():
    return SimpleNamespace(
        header=SimpleNamespace(),
        STATE_NO_DATA=0,
        STATE_STALE=1,
        STATE_RTK_FIXED=6,
        STATE_RTK_FLOAT=7,
        STATE_UNKNOWN_QUALITY=11,
        QUALITY_UNKNOWN=-1,
        SATELLITES_UNKNOWN=65535,
        COVARIANCE_SOURCE_UNKNOWN=0,
        COVARIANCE_SOURCE_RECEIVER=1,
        LINK_UP=1,
        LINK_DOWN=2,
        CORRECTION_DISABLED=1,
        CORRECTION_DOWN=2,
        CORRECTION_UP=3,
        solution_epoch_valid=False,
        velocity_stamp_valid=False,
        velocity_matches_fix=False,
    )


def test_standard_status_follows_the_published_fix():
    data = {
        "state": "RTK_FLOAT", "receiver_quality": 5, "satellites": 14,
        "measurement_age_s": .375, "serial_state": "OPEN",
        "ntrip": {"state": "STREAMING", "rtcm_age_s": .125, "corrections_fresh": True},
    }
    message = populate_status(
        status_message(), data, "publication", "gnss_link",
        now=11., last_fix=FixSample("receiver fix", 10.5, True, 37),
        last_velocity=VelocitySample("receiver velocity", 10.75, 37, .125),
        velocity_valid=True, timeout=3.,
    )
    assert message.state == message.STATE_RTK_FLOAT
    assert message.fix_stamp_valid and message.fix_stamp == "receiver fix"
    assert message.fix_age_s == .5 and message.measurement_age_s == .375
    assert message.velocity_age_s == .25
    assert message.velocity_stamp_valid and message.velocity_stamp == "receiver velocity"
    assert message.velocity_matches_fix and message.speed_accuracy_mps == .125
    assert message.solution_epoch_valid and message.solution_epoch_ms == 37
    assert message.position_covariance_source == message.COVARIANCE_SOURCE_RECEIVER
    assert message.link_state == message.LINK_UP
    assert message.correction_state == message.CORRECTION_UP and message.corrections_fresh
    assert message.header.stamp == "publication" and message.header.frame_id == "gnss_link"


def test_standard_no_data_and_stale_no_fix_use_unknown_values():
    data = {
        "state": "NO_DATA", "serial_state": "DISCONNECTED",
        "ntrip": {"state": "PASSWORD_NOT_CONFIGURED", "corrections_fresh": False},
    }
    message = populate_status(
        status_message(), data, "publication", "gnss_link",
        now=11., last_fix=None, last_velocity=None, velocity_valid=False, timeout=3.,
    )
    assert message.state == message.STATE_NO_DATA and not message.fix_stamp_valid
    assert message.receiver_quality == message.QUALITY_UNKNOWN
    assert message.satellites == message.SATELLITES_UNKNOWN
    assert math.isnan(message.fix_age_s) and math.isnan(message.velocity_age_s)
    assert message.link_state == message.LINK_DOWN
    assert message.correction_state == message.CORRECTION_DOWN
    message = populate_status(
        status_message(), {**data, "state": "STALE", "measurement_age_s": 8.},
        "publication", "gnss_link", now=11., last_fix=FixSample("no-fix sample", 11., False, None),
        last_velocity=VelocitySample("old sample", 3., 12, 0.),
        velocity_valid=True, timeout=3.,
    )
    assert message.state == message.STATE_STALE and message.fix_stamp_valid
    assert message.fix_age_s == 0. and message.measurement_age_s == message.velocity_age_s == 8.
    assert message.position_covariance_source == message.COVARIANCE_SOURCE_UNKNOWN
    assert not message.velocity_stamp_valid and not message.velocity_matches_fix
    assert math.isnan(message.speed_accuracy_mps)


def test_receiver_epoch_unwraps_midnight_and_gps_week_without_rejuvenating_replays():
    for period in (86_400_000, 604_800_000):
        epoch = ReceiverEpoch(period)
        assert epoch.unwrap(period - 100) == period - 100
        assert epoch.unwrap(100) == period + 100
        assert epoch.unwrap(period - 100) == period - 100
        assert epoch.unwrap(100) == period + 100


def test_fresh_velocity_from_a_different_epoch_is_not_associated():
    message = populate_status(
        status_message(),
        {"state": "RTK_FIXED", "serial_state": "OPEN",
         "ntrip": {"state": "STREAMING", "corrections_fresh": True}},
        "now", "gnss_link", now=11.,
        last_fix=FixSample("fix", 10.8, True, 1500),
        last_velocity=VelocitySample("velocity", 10.7, 1400, math.nan),
        velocity_valid=True, timeout=3.,
    )
    assert message.velocity_stamp_valid and not message.velocity_matches_fix
    assert math.isnan(message.speed_accuracy_mps)
