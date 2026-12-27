# SPDX-License-Identifier: MulanPSL-2.0
"""Read-only recovery evidence scoped to one pose correction."""
import math
import time
from collections import deque

from .slam_motion import compose, advance

MAX_AGE = 3.0  # Same budget as the scan gate warning.
SECOND = 1_000_000_000


def stamp_ns(stamp):
    return stamp.sec * SECOND + stamp.nanosec


def near(a, b, distance, yaw):
    return (math.hypot(a[0]-b[0], a[1]-b[1]) <= distance
            and abs(math.remainder(a[2]-b[2], 2*math.pi)) <= yaw)


class ReviewEvidence:
    def __init__(self, correction):
        self.correction = correction
        self.streams = {}
        self.scans = deque(maxlen=128)
        self.match = 0

    def record(self, name, stamp):
        # Replayed/frozen messages cannot renew the wall-clock lease.
        if stamp <= max(self.correction, self.streams.get(name, (0,))[0]):
            return False
        self.streams[name] = stamp, time.monotonic()
        return True

    def paused_scan(self, scan, match):
        # No engine progress during a hold. Check live lidar against the
        # frozen match and stable odometry instead of expecting a new match.
        self.paused = True
        self._sample(scan, match)

    def progress(self, scan, match):
        if not getattr(self, "paused", False):
            self._sample(scan, match)

    def _sample(self, scan, match):
        if not self.record("Paused scan" if getattr(self, "paused", False) else "SLAM engine", scan):
            return
        now = time.monotonic()
        if match != self.match:
            self.scans.clear()
        self.match = match
        self.scans.append((scan, now))

    def blocker(self, clock, previous, lookup, latest):
        now = time.monotonic()
        for name in ("Lidar", "Odometry", "Paused scan" if getattr(self, "paused", False) else "SLAM engine"):
            if name not in self.streams:
                return f"Waiting for new {name} data after the correction."
            stamp, received = self.streams[name]
            if now - received > MAX_AGE or not -0.5 <= (clock-stamp)/SECOND <= MAX_AGE:
                return f"{name} data is stale or timestamps are inconsistent."
        scan = self.scans[-1][0]
        if not self.match or self.match > scan:
            return "SLAM has no valid laser match or usable scan."
        if not previous or previous[0] != self.match:
            return "Waiting for the latest SLAM match to pair with odometry."
        for label in ("odom", "map"):
            sample = latest(label)
            if not sample or sample[0] <= self.correction or not -0.5 <= (clock-sample[0])/SECOND <= MAX_AGE:
                return f"Missing or stale {label} TF."
            if not all(math.isfinite(v) for v in sample[1]):
                return f"Invalid {label} TF."
            if label == "odom" and sample[0] < scan:
                return "Waiting for odometry TF to cover the latest scan."
            if label == "map":
                if sample[0] < scan:
                    return "Waiting for map TF to cover the latest scan."
                map_odom = sample[1]
        current = lookup(scan)
        if current is None or not all(math.isfinite(v) for v in current):
            return "Missing or invalid odometry TF at the SLAM scan time."
        predicted = advance(previous[1], previous[2], current)
        if not near(compose(map_odom, current), predicted, .1, math.radians(5)):
            return "Map TF disagrees with the last verified SLAM pose."
        if not getattr(self, "paused", False) and self.match > self.correction and (clock-self.match)/SECOND <= MAX_AGE:
            return ""
        # A stopped robot may never produce another /pose. Require distinct
        # motion-filtered scans with stable TF over at least 0.3 s.
        anchor = next((s for s, at in reversed(self.scans)
                       if .3 <= (scan-s)/SECOND <= MAX_AGE and now-at <= MAX_AGE), None)
        if anchor is None:
            return "Waiting for consecutive stationary SLAM scans or a new pose."
        before = lookup(anchor)
        if before is None or not near(before, current, .02, math.radians(2)):
            return "Stationary odometry TF not verified. Waiting for stable scans."
        return ""
