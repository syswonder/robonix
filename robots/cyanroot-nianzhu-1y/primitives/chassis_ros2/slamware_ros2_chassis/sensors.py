"""Turn backend samples into contract messages (spec section 7, P8, P11).

Pure functions: no I/O, no state. Each returns a plain dict.
"""
from __future__ import annotations

import math
from typing import Iterable, Optional

from .backend import (GridSample, HealthSample, ImuSample, OdomSample, Pose2D, ScanPoint,
                      wrap_angle)
from .config import Config

UNKNOWN = -1.0


def odom_message(sample: OdomSample, cfg: Config) -> dict:
    """O1: frames from the config, yaw in (-pi, pi], body-frame velocity."""
    return {"frame_id": cfg.odom_frame, "child_frame_id": cfg.base_frame,
            "x": sample.pose.x, "y": sample.pose.y, "yaw": wrap_angle(sample.pose.yaw),
            "vx": sample.vx, "vy": sample.vy, "wz": sample.wz}


def scan_message(points: Iterable[ScanPoint], cfg: Config) -> dict:
    """S1, S2: fixed 360-degree bins, shortest valid range per bin, else +inf."""
    increment = math.radians(cfg.scan_angle_increment_deg)
    count = round(2 * math.pi / increment)
    angle_min = -math.pi
    ranges = [math.inf] * count
    for angle, distance, valid in points:
        if not valid or not cfg.scan_range_min_m <= distance <= cfg.scan_range_max_m:
            continue
        wrapped = (angle + math.pi) % (2 * math.pi) - math.pi
        index = min(count - 1, max(0, math.floor((wrapped - angle_min) / increment)))
        ranges[index] = min(ranges[index], distance)
    return {"frame_id": cfg.laser_frame, "angle_min": angle_min,
            "angle_max": angle_min + (count - 1) * increment, "angle_increment": increment,
            "range_min": cfg.scan_range_min_m, "range_max": cfg.scan_range_max_m,
            "ranges": ranges}


def imu_message(sample: ImuSample, cfg: Config) -> dict:
    """I1: without device orientation, identity quaternion and covariance[0] = -1."""
    covariance = [0.0] * 9
    orientation = sample.orientation
    if orientation is None:
        orientation, covariance[0] = (0.0, 0.0, 0.0, 1.0), -1.0
    return {"frame_id": cfg.imu_frame, "orientation": tuple(orientation),
            "orientation_covariance": tuple(covariance),
            "angular_velocity": tuple(sample.angular_velocity),
            "linear_acceleration": tuple(sample.linear_acceleration)}


def health_state(sample: Optional[HealthSample], extra_faults: Iterable[str] = ()) -> dict:
    """H1: battery first, then estop while engaged, then one reading per fault."""
    sample = sample or HealthSample()
    readings = [_reading("battery", voltage=sample.voltage,
                         battery_percent=sample.battery_percent)]
    if sample.estop:
        readings.append(_reading("estop"))
    for code in list(sample.faults) + list(extra_faults):
        readings.append(_reading(f"fault:{code}"))
    return {"voltage": sample.voltage, "charging": bool(sample.charging),
            "remaining_s": sample.remaining_s, "readings": readings}


def grid_message(sample: GridSample, cfg: Config) -> dict:
    """P11: grid in the map frame."""
    return {"frame_id": cfg.map_frame, "resolution": sample.resolution,
            "width": sample.width, "height": sample.height,
            "origin_x": sample.origin_x, "origin_y": sample.origin_y,
            "data": list(sample.data)}


def pose_message(pose: Pose2D, cfg: Config) -> dict:
    """P8: pose in the map frame, theta in (-pi, pi]."""
    return {"frame_id": cfg.map_frame, "x": pose.x, "y": pose.y,
            "theta": wrap_angle(pose.yaw)}


def _reading(name: str, voltage: float = UNKNOWN, battery_percent: float = UNKNOWN) -> dict:
    return {"name": name, "temp_c": UNKNOWN, "voltage": voltage, "current_a": UNKNOWN,
            "battery_percent": battery_percent}
