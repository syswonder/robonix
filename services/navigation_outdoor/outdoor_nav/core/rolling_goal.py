"""Footprint-safe goal candidates inside a live rolling costmap."""
from collections import deque
import math

import numpy as np


def candidates(grid, position, target, previous, radius, now, allow_unknown=True,
               required=False, limit=4, route=None, target_index=None, progress_index=None,
               guidance=None):
    """Return (goal, temporary) pairs; NavFn must still validate every path."""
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
    if inside and required:
        return [(dict(target), False)]
    result = []
    target_safe = False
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
    if inside:
        trow, tcol = math.floor(ty/res), math.floor(tx/res)
        target_safe = bool(safe[trow, tcol])
        if target_safe:
            result = [(dict(target), False)]
    row, col = math.floor(sy/res), math.floor(sx/res)
    if not (0 <= row < m.height and 0 <= col < m.width and safe[row, col]):
        return result
    # Connectivity prevents an enclosed but geometrically nearer goal from
    # consuming all NavFn retries. The planner still chooses the actual detour.
    reached = np.zeros(safe.shape, dtype=bool)
    reached[row, col] = True
    queue = deque([(row, col)])
    while queue:
        y, x = queue.popleft()
        for dy, dx in ((0,1),(0,-1),(1,0),(-1,0)):
            yy, xx = y+dy, x+dx
            if 0 <= yy < m.height and 0 <= xx < m.width and safe[yy, xx] and not reached[yy, xx]:
                reached[yy, xx] = True
                queue.append((yy, xx))
    rows, cols = np.nonzero(reached)
    lx, ly = (cols+.5)*res, (rows+.5)*res
    x, y = ox+co*lx-si*ly, oy+si*lx+co*ly
    route_points = guidance.points if guidance is not None else route
    if route_points is not None and target_index is not None and not inside:
        # The lookahead target can be outside the rolling window. Advance along
        # the ordered route to its furthest safe station still in the window.
        route_options = []
        progress = (0 if progress_index is None
                    else max(0, min(int(progress_index), int(target_index))))
        for j in range(int(target_index), progress, -1):
            point = route_points[j]
            point_x, point_y = local(point)
            if not (radius <= point_x <= m.width*res-radius
                    and radius <= point_y <= m.height*res-radius):
                continue
            col, row = math.floor(point_x/res), math.floor(point_y/res)
            if not (0 <= row < m.height and 0 <= col < m.width
                    and safe[row, col] and reached[row, col]):
                continue
            candidate = {'x': float(point['x']), 'y': float(point['y'])}
            if all(math.hypot(candidate['x']-v['x'], candidate['y']-v['y'])
                   >= max(radius, 2*res) for v, _ in route_options):
                route_options.append((candidate, True))
                if len(route_options) >= limit:
                    break
        if route_options:
            return route_options
    distance_sq = (x-target['x'])**2+(y-target['y'])**2
    if guidance is not None and target_index is not None:
        # Route progress replaces the old local target-prev direction. It is
        # unaffected by a hook or long backtrack at the end of the route.
        target_progress = guidance.station_progress(target_index)
        current_progress = guidance.station_progress(
            progress_index if progress_index is not None else getattr(guidance, 'index', 0))
        if inside and not target_safe:
            bypass = max(2.0, 3.0 * radius)
            spatial = distance_sq <= bypass*bypass
        else:
            spatial = np.ones(distance_sq.shape, dtype=bool)
        order = np.flatnonzero(spatial)
        order = order[np.argsort(distance_sq[order], kind='stable')]
        for i in order:
            p = {'x':float(x[i]), 'y':float(y[i])}
            progress = guidance.point_progress(p, hint_m=target_progress)['progress_m']
            route_ok = (progress > current_progress + 1e-6
                        and progress <= target_progress + 1e-6)
            if not route_ok:
                continue
            if all(math.hypot(p['x']-v['x'], p['y']-v['y']) >= max(radius, 2*res)
                   for v, _ in result):
                result.append((p, not inside))
                if len(result) >= limit:
                    break
        return result
    dx, dy = target['x']-previous['x'], target['y']-previous['y']
    norm = math.hypot(dx, dy)
    if norm < 1e-6:
        return result
    forward = (x-position['x'])*dx+(y-position['y'])*dy > 0
    along_target = (x-target['x'])*dx+(y-target['y'])*dy
    if inside and not target_safe:
        # The optional shape guide is blocked: look beside it or just beyond it.
        bypass = max(2.0, 3.0 * radius)
        valid = forward & (along_target >= -1e-6) & (distance_sq <= bypass*bypass)
    else:
        valid = forward & (along_target <= 1e-6)
    order = np.flatnonzero(valid)
    order = order[np.argsort(distance_sq[order], kind='stable')]
    for i in order:
        p = {'x':float(x[i]), 'y':float(y[i])}
        if all(math.hypot(p['x']-v['x'], p['y']-v['y']) >= max(radius, 2*res) for v,_ in result):
            result.append((p, not inside))
            if len(result) >= limit:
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


def stops_before_guide(poses, previous, target, tolerance, overshoot_m=None,
                       guidance=None, target_index=None, start_index=None):
    """Reject a path that advances beyond the target along the ordered route."""
    if guidance is not None and target_index is not None:
        target_progress = guidance.station_progress(target_index)
        allowed = tolerance if overshoot_m is None else max(tolerance, overshoot_m)
        return guidance.path_progress(poses, start_index) <= target_progress + allowed + 1e-6
    dx, dy = target['x']-previous['x'], target['y']-previous['y']
    length = math.hypot(dx, dy)
    limit = tolerance * length
    if overshoot_m is not None:
        limit = max(limit, overshoot_m * length)
    return all(math.isfinite(p.pose.position.x) and math.isfinite(p.pose.position.y)
               and (p.pose.position.x-target['x'])*dx+(p.pose.position.y-target['y'])*dy
               <= limit+1e-6 for p in poses)
