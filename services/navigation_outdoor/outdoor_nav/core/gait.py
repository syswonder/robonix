"""Ordered route station and feedback-confirmed gait requests; no motion-state changes."""

from copy import deepcopy
import math

from .guidance import distance, projection, gait_boundary_points, insert_checkpoints

FLAT = 'flat'
STAIRS = 'stairs'


def chassis_prepared(body, received_age):
    """Gait changes and motion have distinct preconditions."""
    age = body.get('motion_feedback_age_s')
    return (body.get('ready_for_gait_change') is True and body.get('gait_output_enabled') is True
            and type(age) in (int, float) and 0 <= age < 1.
            and 0 <= received_age < 1. and age + received_age < 1.)


def route_length(reference):
    return sum(distance(a, b) for a, b in zip(reference, reference[1:]))


def validate_intervals(reference, intervals):
    if not isinstance(intervals, list) or len(intervals) > 8192:
        raise ValueError("intervals must be a bounded list")
    total, previous, result = route_length(reference), 0.0, []
    for raw in intervals:
        if not isinstance(raw, dict):
            raise ValueError("A gait interval must be an object")
        a, b = raw.get("start_m"), raw.get("end_m")
        if not all(type(x) in (int, float) and math.isfinite(x) for x in (a, b)):
            raise ValueError("Gait interval stations must be finite")
        if not 0 <= a < b <= total + 1e-6 or a < previous - 1e-6:
            raise ValueError("Gait intervals must follow the submitted route arc length")
        gait, code = raw.get("gait"), raw.get("gait_code")
        if gait not in (FLAT, STAIRS, "unknown"):
            raise ValueError("Unknown gait annotation")
        if code is not None and (type(code) is not int or not 0 <= code <= 0xffffffff):
            raise ValueError("Invalid actual gait code")
        # Raw codes are survey provenance only. The map provider checks its own code table.
        previous = b
        result.append({**deepcopy(raw), "start_m": float(a), "end_m": float(b)})
    return result


class RouteStation:
    """Reversible route projection; an implausible jump needs fresh confirmation."""

    def __init__(self, reference, checkpoints=(),
                 max_speed=math.inf, position_slack=1., confirm_s=1.):
        reference = insert_checkpoints(reference, checkpoints)
        self.points = [reference[0]]
        for point in reference[1:]:
            if distance(self.points[-1], point) > 1e-6:
                self.points.append(point)
        self.offsets = [0.]
        for a, b in zip(self.points, self.points[1:]):
            self.offsets.append(self.offsets[-1] + distance(a, b))
        self.index, self.station, self.high_water = 0, 0., 0.
        self.ready, self.revision = True, 0
        self.max_speed, self.position_slack, self.confirm_s = max_speed, position_slack, confirm_s
        self.previous = self.last_time = self.last_stamp = None
        self.pending = None

    def update(self, point, now=None):
        stamp = point.get('stamp_s')
        if stamp is not None and stamp == self.last_stamp:
            return self.station
        self.last_stamp = stamp
        if len(self.points) < 2:
            return 0.
        candidates = []
        for i, (a, b) in enumerate(zip(self.points, self.points[1:])):
            hit = projection(point, [a, b])
            candidates.append((hit['distance_m'], self.offsets[i]+hit['offset_m'], i))
        nearest = min(d for d, _, _ in candidates)
        # At crossings use continuity only as a tie-break, never as a forward latch.
        best = min((c for c in candidates if c[0] <= nearest+1e-6),
                   key=lambda c: abs(c[1]-self.station))
        moved = distance(point, self.previous) if self.previous is not None else 0.
        local = candidates[self.index]
        if (abs(best[2]-self.index) > 1 and local[0] <= nearest+self.position_slack
                and abs(best[1]-self.station) > moved+self.position_slack):
            best = local
        if (self.previous is not None and best[2] == self.index+1 and
                self.offsets[self.index] < local[1] < self.offsets[self.index+1] and
                local[0] <= self.position_slack and best[1]-self.offsets[best[2]] <= self.position_slack):
            # On the inside of a bend both projections are plausible. Keep the
            # incoming leg until it ends or the pose clearly follows the exit.
            best = local
        _, station, index = best
        elapsed = max(0., now-self.last_time) if now is not None and self.last_time is not None else None
        jumped = (self.previous is not None and abs(index-self.index) > 1 and
                  abs(station-self.station) > moved+self.position_slack)
        if self.previous is not None and elapsed is not None:
            jumped |= moved > self.max_speed*elapsed+self.position_slack
        if self.pending is not None and distance(point,self.pending[1]) <= self.position_slack:
            jumped = True
        if jumped:
            clock = now if now is not None else 0.
            if (self.pending is None or
                    distance(point, self.pending[1]) > self.position_slack):
                self.pending = (clock, dict(point))
            ambiguous = any(abs(s-station) > self.position_slack and d <= nearest+.05
                            for d,s,_ in candidates)
            if now is None or ambiguous or clock-self.pending[0] < self.confirm_s:
                self.ready = False
                return self.station
            self.revision += 1
            self.high_water = station
        elif station < self.high_water-self.position_slack:
            self.revision += 1
            self.high_water = station
        self.high_water = max(self.high_water, station)
        self.pending = None
        self.ready = True
        self.index, self.station = index, station
        self.previous, self.last_time = dict(point), now
        return station


class GaitSchedule:
    def __init__(self, reference, intervals, **tracking):
        self.intervals = validate_intervals(reference, intervals)
        self.route = RouteStation(reference, gait_boundary_points(reference, self.intervals), **tracking)
        self.gaits = []
        for interval in self.intervals:
            if not self.gaits or self.gaits[-1] != interval['gait']:
                self.gaits.append(interval['gait'])
        self.target = None
        self.last_sent, self.attempts = -math.inf, 0
        self.switch_started = None
        self.prepare_started = None
        self.failed = False

    def desired(self, station):
        for item in reversed(self.intervals):
            if item['start_m'] <= station <= item['end_m']:
                return item['gait'] if item['gait'] in (FLAT, STAIRS) else None
        return None

    def tick(self, position, now, actual, feedback_age_s, eligible, stopped=False,
             timeout_s=5., prepare_timeout_s=15., guidance=None, motion_ready=True):
        station = self.route.update(position, now)
        if not self.route.ready:
            self.switch_started = self.prepare_started = None
            return None, dict(automatic=True, target_gait=self.target, actual_gait=actual,
                             confirmed=False, feedback_fresh=False, attempts=self.attempts,
                             route_progress_m=station, reason='route_position_unconfirmed',
                             failed=False, motion_allowed=False, local_avoidance_enabled=self.target != STAIRS,
                             rotation_hold=False)
        target = self.desired(station)
        # Follow committed boundaries, not projection jitter. Only a confirmed
        # stop opens alignment: leave stairs first, enter stairs afterwards.
        if guidance is not None:
            if guidance.route_revision != self.route.revision:
                guidance.sync_route(self.route)
            if target is not None:
                leg = len(guidance.aligned)
                target = self.gaits[leg] if leg < len(self.gaits) else None
                if target not in (FLAT, STAIRS):
                    target = None
                elif guidance.aligning_boundary is not None:
                    target = FLAT
        if target != self.target:
            self.target, self.last_sent, self.attempts = target, -math.inf, 0
            self.switch_started = self.prepare_started = None
        fresh = math.isfinite(feedback_age_s) and 0 <= feedback_age_s < 1.
        confirmed = target is not None and fresh and actual == target and motion_ready is True
        if confirmed:
            self.switch_started = self.prepare_started = None
        elif self.prepare_started is None:
            self.prepare_started = now
        preparing_expired = (self.switch_started is None and self.prepare_started is not None
                             and now - self.prepare_started >= prepare_timeout_s)
        confirmation_expired = (self.switch_started is not None
                                and now - self.switch_started >= timeout_s)
        if target is None or preparing_expired or confirmation_expired:
            self.failed = True
        command = None
        if not self.failed and not confirmed and eligible and stopped and now - self.last_sent >= 1.:
            command, self.last_sent = target, now
            if self.switch_started is None:
                self.switch_started = now
            self.attempts += 1
        reason = ("unknown_route_gait" if target is None else
                  "gait_prepare_timeout" if self.failed and preparing_expired else
                  "gait_switch_timeout" if self.failed else
                  None if confirmed else
                  "stopping_before_gait_switch" if not stopped else
                  "waiting_for_eligible_state" if not eligible else
                  "gait_feedback_stale" if not fresh else "gait_not_confirmed_retrying")
        return command, {
            "automatic": True, "target_gait": target, "actual_gait": actual,
            "confirmed": confirmed, "feedback_fresh": fresh, "attempts": self.attempts,
            "route_progress_m": station, "reason": reason,
            "failed": self.failed, "motion_allowed": confirmed and not self.failed,
            "local_avoidance_enabled": target != STAIRS,
            "rotation_hold": False,
        }
