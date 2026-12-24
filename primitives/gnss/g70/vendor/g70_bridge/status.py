"""Translate G70 telemetry into the standard GnssStatus message."""

import math
from typing import NamedTuple


class FixSample(NamedTuple):
    stamp: object
    received_at: float
    receiver_covariance: bool
    epoch_ms: int | None


class VelocitySample(NamedTuple):
    stamp: object
    received_at: float
    epoch_ms: int | None
    accuracy_mps: float


class ReceiverEpoch:
    def __init__(self, period_ms):
        self.period_ms = period_ms
        self.latest = None

    def unwrap(self, epoch_ms):
        epoch_ms %= self.period_ms
        if self.latest is None:
            self.latest = epoch_ms
            return epoch_ms
        # Choose the nearest cycle without making a delayed sample advance the clock.
        half = self.period_ms // 2
        value = self.latest + (epoch_ms - self.latest + half) % self.period_ms - half
        if value < 0:
            return None
        self.latest = max(self.latest, value)
        return value


def populate_status(message, telemetry, stamp, antenna_frame, *, now, last_fix, last_velocity, velocity_valid, timeout):
    message.header.stamp = stamp
    message.header.frame_id = antenna_frame
    message.state = getattr(
        message, "STATE_" + telemetry["state"], message.STATE_UNKNOWN_QUALITY
    )
    quality = telemetry.get("receiver_quality")
    message.receiver_quality = (
        quality if isinstance(quality, int) and 0 <= quality <= 127
        else message.QUALITY_UNKNOWN
    )
    satellites = telemetry.get("satellites")
    message.satellites = (
        satellites if isinstance(satellites, int) and 0 <= satellites < message.SATELLITES_UNKNOWN
        else message.SATELLITES_UNKNOWN
    )
    for key in ("measurement_age_s", "hdop", "differential_age_s"):
        value = telemetry.get(key)
        setattr(message, key, float(value) if value is not None else math.nan)
    message.utc_time = telemetry.get("utc_time") or ""
    message.fix_stamp_valid = last_fix is not None
    message.fix_age_s = math.nan
    message.position_covariance_source = message.COVARIANCE_SOURCE_UNKNOWN
    if last_fix is not None:
        message.fix_stamp = last_fix.stamp
        message.fix_age_s = now - last_fix.received_at
        if last_fix.receiver_covariance:
            message.position_covariance_source = message.COVARIANCE_SOURCE_RECEIVER
        if last_fix.epoch_ms is not None:
            message.solution_epoch_ms = last_fix.epoch_ms
            message.solution_epoch_valid = True
    message.link_state = message.LINK_UP if telemetry["serial_state"] == "OPEN" else message.LINK_DOWN
    message.link_error = telemetry.get("serial_error") or ""
    correction = telemetry["ntrip"]
    if correction["state"] in ("CONNECTED", "STREAMING"):
        message.correction_state = message.CORRECTION_UP
    elif correction["state"] == "PASSWORD_NOT_CONFIGURED":
        # Configuration is missing, not an intentional disable: consumers must
        # see a failed correction input so the fault is actionable.
        message.correction_state = message.CORRECTION_DOWN
    else:
        message.correction_state = message.CORRECTION_DOWN
    age = correction.get("rtcm_age_s")
    message.correction_age_s = float(age) if age is not None else math.nan
    message.corrections_fresh = correction["corrections_fresh"]
    message.velocity_age_s = math.nan
    message.speed_accuracy_mps = math.nan
    if last_velocity is not None:
        message.velocity_age_s = now - last_velocity.received_at
        if velocity_valid and message.link_state == message.LINK_UP and 0 <= message.velocity_age_s < timeout:
            message.velocity_stamp = last_velocity.stamp
            message.velocity_stamp_valid = True
            if math.isfinite(last_velocity.accuracy_mps) and last_velocity.accuracy_mps > 0:
                message.speed_accuracy_mps = last_velocity.accuracy_mps
            message.velocity_matches_fix = (
                message.solution_epoch_valid and last_velocity.epoch_ms is not None
                and abs(last_velocity.epoch_ms - last_fix.epoch_ms) <= 1
            )
    return message
