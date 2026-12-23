"""Sensor and health outputs (spec section 7, map topics of section 10).

Topic functions return the message to publish as a plain dict, or None when
nothing should be published (provider not active, or backend error: L3, L5).
"""

import math

from .mapping import wrap

UNKNOWN = -1.0


def _topic(core, build):
    with core.lock:
        if not core.active:
            return None
        try:
            return build(core.backend, core.cfg)
        except Exception:  # noqa: BLE001
            return None


def odom(core):
    """O1."""
    def build(backend, cfg):
        o = backend.odometry()
        return {"frame_id": cfg["odom_frame"], "child_frame_id": cfg["base_frame"],
                "x": o.x, "y": o.y, "yaw": wrap(o.yaw), "vx": o.vx, "vy": o.vy, "wz": o.wz}
    return _topic(core, build)


def bin_scan(points, increment, range_min, range_max):
    """S1, S2: raw (angle, range, valid) points into uniform LaserScan bins."""
    count = round(2 * math.pi / increment)
    ranges = [math.inf] * count
    for angle, distance, valid in points:
        if not valid or not (range_min <= distance <= range_max):
            continue
        angle = math.fmod(angle + math.pi, 2 * math.pi)
        angle = (angle + 2 * math.pi if angle < 0 else angle) - math.pi  # [-pi, pi)
        index = min(max(int(math.floor((angle + math.pi) / increment)), 0), count - 1)
        ranges[index] = min(ranges[index], distance)
    return count, ranges


def scan(core):
    def build(backend, cfg):
        increment = math.radians(cfg["scan_angle_increment_deg"])
        count, ranges = bin_scan(backend.scan_points(), increment,
                                 cfg["scan_range_min_m"], cfg["scan_range_max_m"])
        return {"frame_id": cfg["laser_frame"], "angle_min": -math.pi,
                "angle_max": -math.pi + (count - 1) * increment,
                "angle_increment": increment, "range_min": cfg["scan_range_min_m"],
                "range_max": cfg["scan_range_max_m"], "ranges": ranges}
    return _topic(core, build)


def imu(core):
    """I1."""
    def build(backend, cfg):
        sample = backend.imu()
        covariance = [0.0] * 9
        orientation = sample.orientation
        if orientation is None:
            orientation, covariance[0] = (0.0, 0.0, 0.0, 1.0), -1.0
        return {"frame_id": cfg["imu_frame"], "orientation": tuple(orientation),
                "orientation_covariance": tuple(covariance),
                "angular_velocity": tuple(sample.angular_velocity),
                "linear_acceleration": tuple(sample.linear_acceleration)}
    return _topic(core, build)


def _reading(name, battery_percent=None, voltage=None):
    return {"name": name, "temp_c": UNKNOWN,
            "voltage": UNKNOWN if voltage is None else float(voltage),
            "current_a": UNKNOWN,
            "battery_percent": UNKNOWN if battery_percent is None else float(battery_percent)}


def health_state(core):
    """H1, L5; answers in every state after init."""
    with core.lock:
        try:
            if core.backend is None or not core.configured:
                raise RuntimeError("provider is not initialized")
            h = core.backend.health()
        except Exception:  # noqa: BLE001
            return {"voltage": UNKNOWN, "charging": False, "remaining_s": -1,
                    "readings": [_reading("battery"), _reading("fault:backend_unavailable")]}
    readings = [_reading("battery", h.battery_percent, h.voltage)]
    if h.estop:
        readings.append(_reading("estop"))
    readings += [_reading(f"fault:{code}") for code in h.faults]
    return {"voltage": UNKNOWN if h.voltage is None else float(h.voltage),
            "charging": bool(h.charging),
            "remaining_s": -1 if h.remaining_s is None else int(h.remaining_s),
            "readings": readings}


def map_pose(core):
    """P8."""
    def build(backend, cfg):
        x, y, theta = backend.map_pose()
        return {"frame_id": cfg["map_frame"], "x": x, "y": y, "theta": wrap(theta)}
    return _topic(core, build)


def occupancy_grid(core):
    """P11."""
    def build(backend, cfg):
        g = backend.map_grid()
        if len(g.data) != g.width * g.height:
            raise ValueError("grid size mismatch")
        return {"frame_id": cfg["map_frame"], "resolution": g.resolution, "width": g.width,
                "height": g.height, "origin_x": g.origin_x, "origin_y": g.origin_y,
                "data": [max(-1, min(100, int(v))) for v in g.data]}
    return _topic(core, build)
