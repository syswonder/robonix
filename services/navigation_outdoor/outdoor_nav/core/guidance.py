import math
from bisect import bisect_left, bisect_right
from collections.abc import Sequence


def distance(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def projection(point, points):
    best = None
    offset = 0
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b["x"] - a["x"], b["y"] - a["y"]
        norm = dx * dx + dy * dy
        t = (
            max(
                0,
                min(
                    1, ((point["x"] - a["x"]) * dx + (point["y"] - a["y"]) * dy) / norm
                ),
            )
            if norm
            else 0
        )
        foot = {"x": a["x"] + t * dx, "y": a["y"] + t * dy}
        candidate = {
            "point": foot,
            "distance_m": distance(point, foot),
            "segment": i,
            "offset_m": offset + t * math.sqrt(norm),
        }
        if best is None or candidate["distance_m"] < best["distance_m"]:
            best = candidate
        offset += math.sqrt(norm)
    if best is None:
        raise ValueError("A polyline requires at least two points")
    return best


def entered_next_segment(point, a, b, c):
    """Recognize an ordered corner detour, without searching later road arms."""
    current = projection(point, [a, b])
    following = projection(point, [b, c])
    return following["offset_m"] > 0 and following["distance_m"] < current["distance_m"]


def validate_point(value):
    if not isinstance(value, dict) or not all(
        isinstance(value.get(k), (int, float))
        and not isinstance(value[k], bool)
        and math.isfinite(value[k])
        for k in ("x", "y")
    ):
        raise ValueError("A map point requires finite x and y in meters")
    return {k: float(value[k]) for k in ("x", "y")}


def free_via_point(point, grid, radius_m=1.0):
    """Move an occupied temporary station within 1 m; never invent free space.

    The collision-aware planner still has to connect this candidate. Final
    destinations must not be passed through this function.
    """
    if grid is None:
        return point
    meta = grid.info
    resolution = meta.resolution
    col = math.floor((point["x"] - meta.origin.position.x) / resolution)
    row = math.floor((point["y"] - meta.origin.position.y) / resolution)

    def free(x, y):
        return (0 <= x < meta.width and 0 <= y < meta.height
                and 0 <= grid.data[y * meta.width + x] < 50)

    if free(col, row):
        return point
    cells = math.ceil(radius_m / resolution)
    best, best_distance = point, math.inf
    for y in range(max(0, row-cells), min(meta.height, row+cells+1)):
        for x in range(max(0, col-cells), min(meta.width, col+cells+1)):
            if not free(x, y):
                continue
            candidate = {"x": meta.origin.position.x + (x+.5)*resolution,
                         "y": meta.origin.position.y + (y+.5)*resolution}
            delta = distance(point, candidate)
            if delta <= radius_m and delta < best_distance:
                best, best_distance = candidate, delta
    return best


def observed_obstacle(point, grid, robot, now_s, timeout_s=3.0, scan=None):
    """Only known occupied cells in the live lidar's six-metre marking range."""
    if grid is None or grid.header.frame_id != "map":
        return False
    stamp = grid.header.stamp.sec + grid.header.stamp.nanosec / 1e9
    if not -0.1 <= now_s-stamp < timeout_s or distance(point, robot) > 6.0:
        return False
    if scan is not None:
        # Confirm a current return near this station, rather than skip on an
        # old mark elsewhere in the rolling map. Live scans use base_link.
        if scan.header.frame_id != 'base_link':
            return False
        dx, dy = point['x']-robot['x'], point['y']-robot['y']
        co, si = math.cos(robot['yaw']), math.sin(robot['yaw'])
        px, py = co*dx+si*dy, -si*dx+co*dy
        hit = False
        for i, value in enumerate(scan.ranges):
            if not (math.isfinite(value) and scan.range_min <= value <= scan.range_max):
                continue
            beam = scan.angle_min+i*scan.angle_increment
            if math.hypot(value*math.cos(beam)-px, value*math.sin(beam)-py) <= .8:
                hit = True
                break
        if not hit:
            return False
    meta = grid.info
    q = meta.origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    dx, dy = point['x']-meta.origin.position.x, point['y']-meta.origin.position.y
    col = math.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/meta.resolution)
    row = math.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/meta.resolution)
    return (0 <= col < meta.width and 0 <= row < meta.height
            and grid.data[row*meta.width+col] >= 99)


def gait_boundary_points(reference, intervals):
    """Interpolate the recorded stations where gait changes, not ordinary samples."""
    stations = sorted({a['end_m'] for a, b in zip(intervals, intervals[1:])
                       if a['gait'] != b['gait']})
    points, offset = [], 0.
    for a, b in zip(reference, reference[1:]):
        length = distance(a, b)
        if length <= 1e-6:
            continue
        for station in stations:
            if offset < station <= offset + length + 1e-6:
                ratio = min(1., (station-offset)/length)
                points.append({k: a[k]+ratio*(b[k]-a[k]) for k in ('x', 'y')})
        offset += length
    return points


def arrived_at_checkpoint(position, previous, checkpoint, tolerance, lateral_m=0.5):
    """The boundary counts as reached when the robot is on it or already past it.

    A gait boundary is a line across the route, not a spot: once the robot has
    crossed it (within ``lateral_m`` of it) it must be able to advance even if
    the exact station point was never touched. Otherwise a replan that restarts
    the schedule behind the robot re-requests the previous gait while the
    chassis already switched, and confirmation never matches. The gait schedule
    allows a wider lateral band: the stairs gait cannot rotate in place, so a
    robot that overshoots at a stair exit never gets back on the line and stays
    in the stairs gait forever.
    """
    if distance(position, checkpoint) <= tolerance:
        return True
    dx, dy = checkpoint["x"] - previous["x"], checkpoint["y"] - previous["y"]
    length = math.hypot(dx, dy)
    if not length:
        return False
    px, py = position["x"] - checkpoint["x"], position["y"] - checkpoint["y"]
    return px * dx + py * dy >= 0 and abs(px * dy - py * dx) / length <= lateral_m


def leg_goal_tolerance(ends_at_checkpoint, configured, boundary_tolerance):
    """A leg that stops at a gait boundary must be driven, not declared reached.

    The controller's goal checker keeps its own tolerance (0.5 m on this
    deployment); a checkpoint closer than that would report "reached" while the
    robot is still short of the boundary and the window would never advance.
    """
    if ends_at_checkpoint:
        return min(configured, boundary_tolerance * 0.5)
    return configured


def insert_checkpoints(reference, checkpoints):
    """Keep checkpoint order while inserting stations that are between survey points."""
    if len(reference) < 2:
        return list(reference)
    result, pending = [], list(checkpoints)
    for a, b in zip(reference, reference[1:]):
        if not result or distance(result[-1], a) > 1e-6:
            result.append(a)
        while pending:
            hit = projection(pending[0], [a, b])
            if hit['distance_m'] > 1e-5:
                break
            point = pending.pop(0)
            if distance(result[-1], point) > 1e-6:
                result.append(point)
    if not result or distance(result[-1], reference[-1]) > 1e-6:
        result.append(reference[-1])
    return result


class SampledPolyline(Sequence):
    """Route stations computed on demand from the retained corners."""

    def __init__(self, corners, max_step=.5):
        self.corners = corners
        self.indices = [0]
        for a, b in zip(corners, corners[1:]):
            self.indices.append(self.indices[-1] + max(1, math.ceil(distance(a, b) / max_step)))
        self.remaining = [0.0] * len(corners)
        for i in range(len(corners) - 2, -1, -1):
            self.remaining[i] = distance(corners[i], corners[i + 1]) + self.remaining[i + 1]

    def __len__(self):
        return self.indices[-1] + 1

    def __getitem__(self, index):
        if isinstance(index, slice):
            return [self[i] for i in range(*index.indices(len(self)))]
        if index < 0:
            index += len(self)
        if not 0 <= index < len(self):
            raise IndexError(index)
        end = bisect_left(self.indices, index)
        if self.indices[end] == index:
            return dict(self.corners[end])
        a, b = self.corners[end - 1:end + 1]
        ratio = (index - self.indices[end - 1]) / (self.indices[end] - self.indices[end - 1])
        return {key: a[key] + (b[key] - a[key]) * ratio for key in ("x", "y")}

    def remaining_length(self, index):
        end = bisect_left(self.indices, index)
        return distance(self[index], self.corners[end]) + self.remaining[end]


class RouteGuidance:
    """Ordered shape guides with dense stations retained for stair tracking."""

    def __init__(self, reference, start, goal, checkpoints=(), checkpoint_tolerance=.25,
                 segmented=False,
                 lookahead_min_m=2., lookahead_max_m=20., cut_tolerance_m=.5):
        self.lookahead_min_m = lookahead_min_m
        self.lookahead_max_m = lookahead_max_m
        self.cut_tolerance_m = cut_tolerance_m
        self.flat_target = None
        points = []
        reference = insert_checkpoints(reference, checkpoints)
        self.checkpoint_tolerance = checkpoint_tolerance
        for point in [start, *reference, goal]:
            point = validate_point(point)
            if not points or distance(points[-1], point) > 1e-6:
                points.append(point)
        # Iterative Ramer-Douglas-Peucker, retaining bends to within 5 cm.
        keep = {0, len(points) - 1}
        keep.update(i for i, point in enumerate(points)
                    if any(distance(point, checkpoint) < 1e-6 for checkpoint in checkpoints))
        anchors = sorted(keep)
        pending = list(zip(anchors, anchors[1:]))
        while pending:
            a, b = pending.pop()
            if b - a < 2:
                continue
            errors = [
                projection(points[i], [points[a], points[b]])["distance_m"]
                for i in range(a + 1, b)
            ]
            offset = max(range(len(errors)), key=errors.__getitem__)
            if errors[offset] > 0.05:
                middle = a + 1 + offset
                keep.add(middle)
                pending.extend(((a, middle), (middle, b)))
        offsets = [0.]
        for a, b in zip(points, points[1:]):
            offsets.append(offsets[-1]+distance(a, b))
        approach = distance(start, reference[0]) if reference else 0.
        self.source_stations = [offsets[i]-approach for i in sorted(keep)]
        self.route_revision = None
        self.matched_station = None
        corners = [points[i] for i in sorted(keep)]
        self.corner_offsets = [0.]
        for a, b in zip(corners, corners[1:]):
            self.corner_offsets.append(self.corner_offsets[-1] + distance(a, b))
        self.segmented = segmented
        self.points = SampledPolyline(corners, 4.0 if segmented else .5)
        self.bends = set(self.points.indices[1:])
        self.index = min(1, len(self.points) - 1)
        self.skipped = set()
        self.adjusted = {}
        self.checkpoints = {index for index in self.points.indices
                            if any(distance(self.points[index], p) < 1e-6 for p in checkpoints)}
        self.boundary_headings = {}
        for i in sorted(self.checkpoints):
            if i + 1 < len(self.points):
                a, b = self.points[i], self.points[i+1]
                self.boundary_headings[i] = math.atan2(b['y']-a['y'], b['x']-a['x'])
        self.aligned = set()
        self.aligning_boundary = None

    def sync_route(self, route):
        """Use the gait scheduler's location, including confirmed backwards relocation."""
        if not route.ready or len(self.source_stations) < 2:
            return
        station = route.station
        end = min(len(self.source_stations)-1, max(1, bisect_right(self.source_stations, station)))
        a, b = self.source_stations[end-1:end+1]
        fraction = min(1., max(0., (station-a)/(b-a))) if b > a else 1.
        low, high = self.points.indices[end-1:end+1]
        index = min(len(self.points)-1, low+int(fraction*(high-low))+1)
        relocated = route.revision != self.route_revision
        if relocated:
            self.aligning_boundary = None
            self.aligned = {i for i in self.boundary_headings
                            if self.source_stations[self.points.indices.index(i)] < station-self.checkpoint_tolerance}
            self.skipped.clear()
            self.adjusted.clear()
        self.route_revision = route.revision
        self.matched_station = station
        if relocated:
            boundary = self.pending_boundary()
            self.index = min(index, boundary) if boundary is not None else index

    def pending_boundary(self):
        return next((i for i in self.boundary_headings if i not in self.aligned), None)

    def begin_alignment(self, index):
        if index != self.pending_boundary():
            raise ValueError("Out-of-order gait alignment")
        self.aligning_boundary = index

    def complete_boundary(self, index):
        if index != self.pending_boundary():
            raise ValueError("Out-of-order gait alignment")
        self.flat_target = None
        self.aligning_boundary = None
        self.aligned.add(index)
        self.index = max(self.index, index+1)

    def next_waypoint(self, position):
        index = self.flat_target if self.flat_target is not None else self.index
        # At a gait boundary, show the outgoing waypoint while aligning.
        if (index in self.boundary_headings and index not in self.aligned
                and distance(position, self.points[index]) <= self.checkpoint_tolerance):
            index += 1
        target = self.target(index)
        dx, dy = target['x'] - position['x'], target['y'] - position['y']
        return {'x': target['x'], 'y': target['y'],
                'yaw_rad': math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else None}

    def reference_deviation(self, position):
        # Use ordered progress so a nearby crossing cannot select another road.
        segment = bisect_left(self.points.indices, self.index)
        corners = self.points.corners
        return projection(position, [corners[max(0, segment-1)], corners[segment]])['distance_m']

    @property
    def final_leg(self):
        return self.index == len(self.points) - 1

    def remaining_length(self, position):
        return distance(position, self.target(self.index)) + self.points.remaining_length(self.index)

    def target(self, index):
        return self.adjusted.get(index, self.points[index])

    def station_progress(self, index):
        """Arc length from the route start to a sampled station index."""
        if not self.points.corners:
            return 0.
        k = bisect_left(self.points.indices, index)
        if k < len(self.points.indices) and self.points.indices[k] == index:
            return self.corner_offsets[k]
        if k == 0:
            return 0.
        if k >= len(self.points.corners):
            return self.corner_offsets[-1]
        a, b = self.points.indices[k-1:k+1]
        fraction = (index - a) / (b - a)
        return self.corner_offsets[k-1] + fraction * distance(
            self.points.corners[k-1], self.points.corners[k])

    def point_progress(self, point, hint_m=None):
        """Project a map point onto the ordered route and return its arc progress.

        Near parallel or crossing legs can project to more than one segment; a
        previous-path hint keeps a path monotonic instead of jumping legs.
        """
        candidates = []
        for i, (a, b) in enumerate(zip(self.points.corners, self.points.corners[1:])):
            hit = projection(point, [a, b])
            candidates.append((hit['distance_m'], self.corner_offsets[i] + hit['offset_m'], i))
        if not candidates:
            return {'progress_m': 0., 'distance_m': math.inf, 'segment': 0}
        minimum = min(item[0] for item in candidates)
        if hint_m is None:
            chosen = min(candidates, key=lambda item: (item[0], item[1]))
        else:
            near = [item for item in candidates if item[0] <= minimum + 0.3]
            chosen = min(near, key=lambda item: (abs(item[1] - hint_m), item[0]))
        return {'progress_m': chosen[1], 'distance_m': minimum, 'segment': chosen[2]}

    def path_progress(self, poses, start_index=None):
        """Highest ordered route progress reached by map-frame path poses."""
        hint = self.station_progress(start_index) if start_index is not None else None
        highest = -math.inf
        for pose in poses:
            position = getattr(getattr(pose, 'pose', None), 'position', pose)
            point = ({'x': position.x, 'y': position.y} if hasattr(position, 'x') else position)
            hit = self.point_progress(point, hint)
            highest = max(highest, hit['progress_m'])
            hint = hit['progress_m']
        return highest

    def lookahead_index(self, position):
        """Measure chord error on the ordered route, independent of avoidance offset."""
        if self.final_leg or self.index in self.checkpoints:
            return self.index
        stop = min((i for i in self.checkpoints if i > self.index), default=len(self.points)-1)
        # Progress can lead the projection by the ordinary arrival tolerance.
        # Project only on the current leg, not a nearby return leg of a U-turn.
        end = bisect_left(self.points.indices, self.index)
        a, b = self.points.corners[end-1:end+1]
        start = projection(position, [a, b])["point"]
        previous = start
        ahead = 0.
        bends = []
        target = self.index
        minimum_reached = False
        for i in range(self.index, stop+1):
            point = self.points[i]
            ahead += distance(previous, point)
            if ahead > self.lookahead_max_m + 1e-6:
                break
            # A shorter minimum follows bends more closely; a longer one gives
            # the planner more room to detour. Never extend past a gait boundary.
            if not minimum_reached:
                target = i
                minimum_reached = ahead + 1e-6 >= self.lookahead_min_m
            # Keep the first sample at the minimum even if its chord cuts the bend.
            if minimum_reached and any(
                projection(v, [start, point])["distance_m"] > self.cut_tolerance_m
                for v in bends
            ):
                break
            target = i
            if i in self.bends:
                bends.append(point)
            previous = point
        return target

    def window(self, position, sparse=False):
        """One adaptive flat goal, or the dense stair/segmented window."""
        sparse = sparse and not self.segmented
        while not self.final_leg:
            if self.index in self.checkpoints and self.index not in self.aligned:
                break
            if self.index in self.skipped or self.index in self.aligned:
                self.index += 1
                continue
            a, b = self.target(self.index - 1), self.target(self.index)
            dx, dy = b["x"] - a["x"], b["y"] - a["y"]
            px, py = position["x"] - b["x"], position["y"] - b["y"]
            crossed = px * dx + py * dy >= 0
            length = math.hypot(dx, dy)
            lateral = abs(px * dy - py * dx) / length if length else distance(position, b)
            turned = entered_next_segment(position, a, b, self.target(self.index + 1))
            if distance(position, b) > 0.6 and not (crossed and lateral <= 1.5) and not turned:
                break
            self.index += 1
        self.flat_target = self.lookahead_index(position) if sparse else None
        if sparse:
            return (self.flat_target,)
        end, ahead = self.index, distance(position, self.target(self.index))
        # Bound per-replan action calls even for extremely tightly spaced bends.
        while end not in self.checkpoints and end + 1 < len(self.points) and end - self.index < 11:
            segment = distance(self.points[end], self.points[end + 1])
            if ahead + segment > 6.0 + 1e-6:
                break
            ahead += segment
            end += 1
        return tuple(range(self.index, end + 1))
