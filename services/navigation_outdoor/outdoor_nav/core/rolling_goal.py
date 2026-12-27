"""Footprint-safe goal candidates inside a live rolling costmap."""
from bisect import bisect_left
from collections import deque
import math

import numpy as np

from .guidance import distance, projection


def _on_preview(x, y, start, guidance, target_index):
    """Project reachable cells onto this preview, not a later parallel road."""
    lo = bisect_left(guidance.points.indices, guidance.index)
    hi = bisect_left(guidance.points.indices, target_index)
    line = [start, *guidance.points.corners[lo:hi], guidance.points[target_index]]
    nearest = np.full(x.shape, np.inf)
    valid = np.zeros(x.shape, dtype=bool)
    for i, (a, b) in enumerate(zip(line, line[1:])):
        dx, dy = b['x']-a['x'], b['y']-a['y']
        if not (dx or dy):
            continue
        t = ((x-a['x'])*dx+(y-a['y'])*dy)/(dx*dx+dy*dy)
        u = np.clip(t, 0., 1.)
        d = (x-a['x']-u*dx)**2+(y-a['y']-u*dy)**2
        closer = d < nearest
        valid[closer] = ((i > 0) | (t[closer] > 0)) & ((i < len(line)-2) | (t[closer] <= 1.))
        nearest[closer] = d[closer]
    return valid


def _clearance(grid, radius, allow_unknown):
    m = grid.info
    res = m.resolution
    costs = np.asarray(grid.data).reshape(m.height, m.width)
    blocked = (costs >= 100) | ((costs < 0) & (not allow_unknown))
    margin = radius + res/math.sqrt(2)
    cells = math.ceil(margin/res)
    safe = (costs < 99) & ((costs >= 0) | allow_unknown)
    padded = np.pad(blocked, cells, constant_values=True)
    for dy in range(-cells, cells+1):
        for dx in range(-cells, cells+1):
            if math.hypot(dx, dy)*res <= margin:
                safe &= ~padded[cells+dy:cells+dy+m.height, cells+dx:cells+dx+m.width]
    return safe


def _connected(safe, row, col):
    height, width = safe.shape
    # Connectivity prevents an enclosed but geometrically nearer goal from
    # consuming all NavFn retries. The planner still chooses the actual detour.
    reached = np.zeros(safe.shape, dtype=bool)
    reached[row, col] = True
    queue = deque([(row, col)])
    while queue:
        y, x = queue.popleft()
        for dy, dx in ((0,1),(0,-1),(1,0),(-1,0)):
            yy, xx = y+dy, x+dx
            if 0 <= yy < height and 0 <= xx < width and safe[yy, xx] and not reached[yy, xx]:
                reached[yy, xx] = True
                queue.append((yy, xx))
    return reached


def candidates(grid, position, guidance, target_index, radius, now, allow_unknown=True, limit=4):
    """Return (goal, temporary) pairs; NavFn must still validate every path."""
    target = guidance.points[target_index]
    if grid is None or grid.header.frame_id != 'map':
        return []
    stamp = grid.header.stamp
    if not -.1 <= now-(stamp.sec+stamp.nanosec/1e9) < 3.:
        return []
    m = grid.info
    q = m.origin.orientation
    if (not math.isfinite(m.resolution) or m.resolution <= 0 or radius <= 0
            or m.width < 1 or m.height < 1 or len(grid.data) != m.width*m.height
            or abs(q.x) > 1e-6 or abs(q.y) > 1e-6
            or abs(q.z*q.z+q.w*q.w-1) > 1e-5):
        return []
    res = m.resolution
    yaw = 2*math.atan2(q.z, q.w)
    co, si = math.cos(yaw), math.sin(yaw)
    ox, oy = m.origin.position.x, m.origin.position.y

    def local(p):
        x, y = p['x']-ox, p['y']-oy
        return co*x+si*y, -si*x+co*y

    tx, ty = local(target)
    sx, sy = local(position)
    if not all(math.isfinite(v) for v in (tx, ty, sx, sy, radius)):
        return []
    inside = radius <= tx <= m.width*res-radius and radius <= ty <= m.height*res-radius
    # Required goals stay exact; NavFn applies its configured arrival tolerance.
    if inside and (target_index in guidance.checkpoints or target_index == len(guidance.points)-1):
        return [(dict(target), False)]
    result = []
    target_safe = False
    safe = _clearance(grid, radius, allow_unknown)
    if inside:
        trow, tcol = math.floor(ty/res), math.floor(tx/res)
        target_safe = bool(safe[trow, tcol])
        if target_safe:
            result = [(dict(target), False)]
    row, col = math.floor(sy/res), math.floor(sx/res)
    if not (0 <= row < m.height and 0 <= col < m.width and safe[row, col]):
        return result
    reached = _connected(safe, row, col)

    def add(point):
        if all(distance(point, other) >= max(radius, 2*res) for other, _ in result):
            result.append((point, not inside))
        return len(result) >= limit

    if not inside:
        for j in range(target_index, guidance.index-1, -1):
            point = guidance.points[j]
            px, py = local(point)
            if not (radius <= px <= m.width*res-radius and radius <= py <= m.height*res-radius):
                continue
            if reached[math.floor(py/res), math.floor(px/res)] and add(point):
                break
        if result:
            return result

    rows, cols = np.nonzero(reached)
    lx, ly = (cols+.5)*res, (rows+.5)*res
    x, y = ox+co*lx-si*ly, oy+si*lx+co*ly
    distance_sq = (x-target['x'])**2+(y-target['y'])**2
    start, _ = guidance.current_projection(position)
    valid = _on_preview(x, y, start, guidance, target_index)
    if inside and not target_safe:
        valid &= distance_sq <= max(2., 3.*radius)**2
    order = np.flatnonzero(valid)
    order = order[np.argsort(distance_sq[order], kind='stable')]
    for i in order:
        if add({'x': float(x[i]), 'y': float(y[i])}):
            break
    return result


def path_within_window(poses, grid):
    """Whether every map-frame path point lies in the live costmap rectangle."""
    m = grid.info
    q = m.origin.orientation
    if (grid.header.frame_id != "map" or not math.isfinite(m.resolution)
            or m.resolution <= 0 or m.width < 1 or m.height < 1
            or len(grid.data) != m.width * m.height
            or abs(q.x) > 1e-6 or abs(q.y) > 1e-6
            or abs(q.z * q.z + q.w * q.w - 1) > 1e-5):
        return False
    yaw = 2 * math.atan2(q.z, q.w)
    co, si = math.cos(yaw), math.sin(yaw)
    ox, oy = m.origin.position.x, m.origin.position.y
    extent_x, extent_y = m.width * m.resolution, m.height * m.resolution
    for pose in poses:
        x = pose.pose.position.x - ox
        y = pose.pose.position.y - oy
        local_x, local_y = co * x + si * y, -si * x + co * y
        if not (math.isfinite(local_x) and math.isfinite(local_y)
                and 0 <= local_x < extent_x
                and 0 <= local_y < extent_y):
            return False
    return True


def _crosses_stairs(a, b, stairs, tolerance):
    # A flat detour can cross a parallel stair line without advancing along it.
    dx, dy = b['x']-a['x'], b['y']-a['y']
    for start, end, gate in stairs:
        sx, sy = end['x']-start['x'], end['y']-start['y']
        det = dx*sy - dy*sx
        x, y = start['x']-a['x'], start['y']-a['y']
        if abs(det) < 1e-9:
            if (distance(b, gate) > tolerance
                    and projection(b, (start, end))['distance_m'] < 1e-6):
                return True
            continue
        t, u = (x*sy-y*sx)/det, (x*dy-y*dx)/det
        if 0 < t <= 1 and 0 <= u <= 1:
            if math.hypot(a['x']+t*dx-gate['x'], a['y']+t*dy-gate['y']) > tolerance:
                return True
    return False


def stops_before_guide(poses, guidance, boundary):
    """Check physical passage at the next gait boundary or destination, not a preview point."""
    route = guidance.points
    if len(route) < 2:
        return True
    gate = route[boundary]
    offsets = route.offsets
    end = bisect_left(route.indices, boundary)
    stop = offsets[end]
    tolerance = guidance.checkpoint_tolerance if boundary in guidance.checkpoints else .6
    last = max(guidance.aligned, default=None)
    start = bisect_left(route.indices, last) if last is not None else 0
    entry = offsets[start] if last is not None else None
    stairs = []
    for i, step in ((start, -1), (end, 1)):
        if route.indices[i] not in guidance.checkpoints:
            continue
        j = i
        while 0 <= j+step < len(route.corners):
            stairs.append((route.corners[j], route.corners[j+step], route.corners[i]))
            j += step
            if route.indices[j] in guidance.checkpoints:
                break
    if not poses:
        return False
    previous = None
    for pose in poses:
        pos = pose.pose.position
        point = {'x': pos.x, 'y': pos.y}
        if not (math.isfinite(pos.x) and math.isfinite(pos.y)):
            return False
        if previous is None:
            _, progress = guidance.current_projection(point)
            previous = point
            continue
        if _crosses_stairs(previous, point, stairs, guidance.checkpoint_tolerance):
            return False
        station = guidance.nearby_progress(point, progress, distance(previous, point))
        if entry is not None and station < entry-guidance.checkpoint_tolerance and station < progress:
            return False
        if station > stop + tolerance + 1e-6:
            return False
        # Projection clamps at the endpoint; a segment can run past it and return.
        if (station >= stop-1e-6 and distance(point, gate) > tolerance + 1e-6
                and projection(gate, [previous, point])['distance_m'] <= tolerance):
            return False
        previous, progress = point, station
    return True
