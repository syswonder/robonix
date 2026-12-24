"""Learn a reusable IMU yaw offset from fixed RTK displacement."""

from collections import deque
import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np

from .geometry import wrap


MIN_BASELINE_M = 1.2
POSITION_SIGMA_FACTOR = 8.0
SAMPLE_SPACING_M = 0.10
MAX_HEADING_SPREAD = math.radians(40)
MAX_FORWARD_ERROR = math.radians(55)
CONFIRMATION_TOLERANCE = math.radians(12)
UPDATE_DEADBAND = math.radians(3)
APPLY_RATE = math.radians(5)
MAX_FIX_IMU_SKEW_S = 0.35
MAX_LATERAL_FRACTION = 0.12


def apply_manual_heading(config, engine, payload):
    """Save first, then re-anchor the stopped RTK estimator's heading."""
    offset, old = payload['offset_rad'], payload['old_offset_rad']
    if (config['estimator_mode'] != 'rtk' or engine.fault
            or not config['fusion']['auto_heading_calibration']):
        raise ValueError('Manual heading calibration cannot be applied in the current localization mode')
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in (offset, old)):
        raise ValueError('Invalid heading offset')
    if abs(wrap(engine.heading_offset-old)) > 1e-6:
        raise ValueError('Heading configuration has changed; recalibrate')
    calibration = HeadingCalibration(config)
    calibration.target = wrap(offset)
    calibration.saved = False
    calibration.survey = {k:payload[k] for k in ('start', 'end', 'points', 'course_deg',
                          'mean_heading_deg', 'distance_m', 'lateral_rms_m', 'samples',
                          'completed_at') if k in payload}
    # Reject malformed records before the atomic replacement of the old file.
    json.dumps(calibration.survey, allow_nan=False)
    calibration.save()
    if not calibration.saved:
        raise ValueError(calibration.storage_error or 'Failed to save heading configuration')
    engine.heading_offset = calibration.target
    engine.initialized, engine.output, engine.last_gyro_at, engine.last_velocity = False, None, None, None
    return dict(ok=True, offset_rad=engine.heading_offset, path=str(calibration.path))


class HeadingCalibration:
    def __init__(self, config):
        imu = config["imu"]
        self.identity = {
            "version": 1,
            "providers": config.get("provider_ids", {}),
            "mounting": imu["base_from_imu_rotation"],
            "declination_rad": imu["magnetic_declination_rad"],
            "antenna_xy_m": config["antenna_xy_m"],
        }
        run_dir = config.get("run_dir")
        self.path = Path(run_dir) / "heading_calibration.json" if run_dir else None
        self.points = deque(maxlen=128)
        self.pending_offset = None
        self.last_fix_at = None
        self.baseline_m = 0.0
        self.confirmations = 0
        self.confirmed = False
        self.saved = False
        self.storage_error = None
        self.target = self.load_offset()
        self.applied = self.target

    def load_offset(self):
        if self.path is not None:
            try:
                record = json.loads(self.path.read_text())
                offset = record["offset_rad"]
                if (
                    record["identity"] == self.identity
                    and type(offset) in (int, float)
                    and abs(offset) <= math.pi
                ):
                    self.confirmed = self.saved = True
                    return float(offset)
            except FileNotFoundError:
                pass
            except (OSError, ValueError, KeyError, TypeError) as error:
                self.storage_error = str(error)
        return 0.0

    def save(self):
        if self.path is None:
            return
        temporary = None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(mode="w", dir=self.path.parent, delete=False) as file:
                temporary = Path(file.name)
                record = {"identity": self.identity, "offset_rad": self.target}
                if hasattr(self, 'survey'):
                    record['survey'] = self.survey
                json.dump(record, file, allow_nan=False)
            temporary.replace(self.path)
            self.saved = True
            self.storage_error = None
        except OSError as error:
            self.storage_error = str(error)
            if temporary is not None:
                try:
                    temporary.unlink(missing_ok=True)
                except OSError:
                    pass

    def reset_segment(self):
        self.points.clear()
        self.baseline_m = 0.0

    def observe(self, position, sigma, yaw, at, max_gap_s):
        if self.last_fix_at is not None:
            if at <= self.last_fix_at:
                return
            if at - self.last_fix_at >= max_gap_s:
                self.reset_segment()
        self.last_fix_at = at
        position = np.asarray(position)
        while self.points:
            headings = [row[2] for row in self.points]
            if np.ptp([wrap(heading - yaw) for heading in (*headings, yaw)]) <= MAX_HEADING_SPREAD:
                break
            self.points.popleft()
        if self.points and np.linalg.norm(position - self.points[-1][0]) < SAMPLE_SPACING_M:
            return
        self.points.append((position, sigma, yaw))
        locations = np.array([row[0] for row in self.points])
        displacement = locations - locations[0]
        distance = float(np.linalg.norm(displacement[-1]))
        self.baseline_m = distance
        noise = max(row[1] for row in self.points)
        if len(self.points) < 4 or distance < max(MIN_BASELINE_M, POSITION_SIGMA_FACTOR * noise):
            return

        forward = displacement[-1] / distance
        along = displacement @ forward
        lateral = displacement @ np.array([-forward[1], forward[0]])
        reversals = np.maximum.accumulate(along) - along
        lateral_rms = np.sqrt(np.mean(lateral**2))
        if (
            np.any(reversals > max(2 * noise, SAMPLE_SPACING_M))
            or lateral_rms > max(2 * noise, MAX_LATERAL_FRACTION * distance)
        ):
            self.points.popleft()
            return
        center = locations - locations.mean(axis=0)
        _, _, axes = np.linalg.svd(center, full_matrices=False)
        direction = axes[0] if axes[0] @ forward > 0 else -axes[0]
        course = math.atan2(direction[1], direction[0])
        headings = [row[2] for row in self.points]
        mean_yaw = math.atan2(np.mean(np.sin(headings)), np.mean(np.cos(headings)))
        offset = wrap(course - mean_yaw)
        self.reset_segment()
        if abs(wrap(offset - self.target)) > MAX_FORWARD_ERROR:
            return
        if (
            self.pending_offset is None
            or abs(wrap(offset - self.pending_offset)) > CONFIRMATION_TOLERANCE
        ):
            self.pending_offset = offset
            return
        confirmed_offset = wrap(self.pending_offset + wrap(offset - self.pending_offset) / 2)
        self.pending_offset = None
        self.confirmations += 1
        if not self.confirmed or abs(wrap(confirmed_offset - self.target)) >= UPDATE_DEADBAND:
            self.target = confirmed_offset
            self.confirmed = True
            self.saved = False
        if not self.saved:
            self.save()

    def advance(self, elapsed):
        limit = APPLY_RATE * min(max(elapsed, 0.0), 0.25)
        delta = max(-limit, min(limit, wrap(self.target - self.applied)))
        self.applied = wrap(self.applied + delta)
        return delta

    def diagnostics(self):
        return {
            "offset_deg": math.degrees(self.applied),
            "target_deg": math.degrees(self.target),
            "baseline_m": self.baseline_m,
            "confirmations": self.confirmations,
            "saved": self.saved,
            "storage_error": self.storage_error,
        }
