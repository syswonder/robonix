"""A confirmed, straight RTK survey. No steering or navigation goals."""
import math
import copy
import secrets
import time


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def forward_obstacle(scan, radius, distance=2.0):
    """Require three adjacent finite returns in the forward swept footprint.

    The scan is already ground-filtered upstream. Ignore self/min-range echoes,
    invalid values and isolated angular returns here; never treat unknown as a hit.
    """
    count = 0
    for i, value in enumerate(scan.ranges):
        angle = scan.angle_min + i * scan.angle_increment
        x, y = value * math.cos(angle), value * math.sin(angle)
        hit = (math.isfinite(value) and max(.5, scan.range_min) <= value <= scan.range_max
               and 0 < x <= distance and abs(y) <= radius)
        count = count + 1 if hit else 0
        if count >= 3:
            return True
    return False


class StraightSurvey:
    DISTANCE = 10.0
    SPEED = .4
    ACTIVE = ('preparing', 'running', 'stopping', 'saving')

    def __init__(self):
        self.phase = 'idle'
        self.target = self.DISTANCE
        self.reason = None
        self.token = None
        self.points = []
        self.distance = 0.
        self.result = None
        self.last_fix = None
        self.started = None
        self.obstacle_frames = 0
        self.scan_stamp = None
        self.stopped_since = None

    @property
    def active(self):
        return self.phase in self.ACTIVE

    def snapshot(self):
        return dict(phase=self.phase, active=self.active, reason=self.reason,
                    distance_m=self.distance, target_m=self.target,
                    speed_mps=self.SPEED, samples=len(self.points),
                    result={k:v for k,v in self.result.items() if k != 'points'} if self.result else None,
                    start=self.points[0] if self.points else None,
                    end=self.points[-1] if self.points else None)

    def prepare(self, now, distance_m=10.):
        if self.active:
            raise ValueError('Heading calibration is already in progress')
        if type(distance_m) not in (int, float) or not math.isfinite(distance_m) or not 1 <= distance_m <= 100:
            raise ValueError('Calibration distance must be between 1 and 100 m')
        self.target = float(distance_m)
        self.token, self.expires = secrets.token_hex(16), now + 60
        return dict(ok=True, token=self.token, distance_m=self.target, speed_mps=self.SPEED)

    def start(self, token, geo, now):
        if self.active:
            raise ValueError('Heading calibration is already in progress')
        if not self.token or token != self.token or now > self.expires:
            raise ValueError('Click start calibration again to reconfirm')
        self.token = None
        self.points, self.distance, self.result = [], 0., None
        self.last_fix, self.reason = None, None
        self.scan_stamp, self.obstacle_frames = None, 0
        self.stopped_since = None
        self.origin = copy.deepcopy(geo['coordinate_reference'])
        self.old_offset = geo.get('heading_calibration', {}).get('offset_rad', 0.)
        self.started, self.phase = now, 'running'
        self.observe(geo)

    def fail(self, reason, canceled=False):
        self.reason = reason
        self.phase = 'canceled' if canceled else 'failed'

    def observe(self, geo):
        stamp = geo.get('diagnostic', {}).get('fix_at')
        if stamp is None or stamp == self.last_fix:
            return
        p = geo['pose']
        self.points.append(dict(x=p['x'], y=p['y'], yaw=p['yaw'],
                                hacc_m=geo['rtk']['horizontal_accuracy_m']))
        self.last_fix = stamp
        self.distance = math.hypot(p['x']-self.points[0]['x'], p['y']-self.points[0]['y'])

    def tick(self, geo, now, stopped, stop_hold_s, obstacle, scan_stamp):
        if self.phase not in ('running', 'stopping'):
            return 0.
        if geo.get('coordinate_reference') != self.origin:
            self.fail('Map coordinates changed during calibration; calibrate again')
            return 0.
        if self.phase == 'running':
            if scan_stamp != self.scan_stamp:
                self.scan_stamp = scan_stamp
                self.obstacle_frames = self.obstacle_frames + 1 if obstacle else 0
            if self.obstacle_frames >= 2:
                self.fail('Obstacle detected within 2 m ahead; calibration stopped and the previous configuration kept')
                return 0.
            self.observe(geo)
            if self.distance < self.target:
                return self.SPEED
            self.phase = 'stopping'
        if stopped:
            self.stopped_since = now if self.stopped_since is None else self.stopped_since
            if now-self.stopped_since >= stop_hold_s:
                self.observe(geo)
                try:
                    self.result = self.fit()
                    self.phase = 'saving'
                except ValueError as error:
                    self.fail(str(error))
        else:
            self.stopped_since = None
        return 0.

    def fit(self):
        if len(self.points) < 4:
            raise ValueError('Not enough valid RTK samples; previous configuration kept')
        a, b = self.points[0], self.points[-1]
        dx, dy = b['x']-a['x'], b['y']-a['y']
        length = math.hypot(dx, dy)
        noise = max(p['hacc_m'] for p in self.points)
        if length < self.target or length < 8*noise:
            raise ValueError('Insufficient RTK displacement or accuracy; previous configuration kept')
        along = [((p['x']-a['x'])*dx+(p['y']-a['y'])*dy)/length for p in self.points]
        lateral = [((p['x']-a['x'])*dy-(p['y']-a['y'])*dx)/length for p in self.points]
        peak = along[0]
        for value in along:
            peak = max(peak, value)
            if peak-value > max(2*noise, .1):
                raise ValueError('The trajectory moved backward noticeably; previous configuration kept')
        rms = math.sqrt(sum(v*v for v in lateral)/len(lateral))
        if rms > max(2*noise, .12*length):
            raise ValueError('The trajectory is not straight enough; recalibrate on flat ground and keep the previous configuration')
        yaw = math.atan2(sum(math.sin(p['yaw']) for p in self.points),
                         sum(math.cos(p['yaw']) for p in self.points))
        # Position-weighted least squares avoids treating GNSS jitter as direction.
        mx = sum(p['x'] for p in self.points)/len(self.points)
        my = sum(p['y'] for p in self.points)/len(self.points)
        xx = sum((p['x']-mx)**2 for p in self.points)
        yy = sum((p['y']-my)**2 for p in self.points)
        xy = sum((p['x']-mx)*(p['y']-my) for p in self.points)
        course = .5*math.atan2(2*xy, xx-yy)
        if math.cos(course)*dx+math.sin(course)*dy < 0:
            course = wrap(course+math.pi)
        correction = wrap(course-yaw)
        return dict(offset_rad=wrap(self.old_offset+correction), old_offset_rad=self.old_offset,
                    correction_deg=math.degrees(correction), course_deg=math.degrees(course),
                    mean_heading_deg=math.degrees(yaw), distance_m=length,
                    lateral_rms_m=rms, samples=len(self.points), completed_at=time.time(),
                    start=dict(a), end=dict(b), points=list(self.points),
                    saved=False)
