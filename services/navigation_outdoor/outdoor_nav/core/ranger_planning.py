"""Ranger's short, ordered NavFn legs. Only inspect cells near the via point."""

import math

from .guidance import distance, free_via_point, observed_obstacle, validate_point
from .scan_health import acquisition_time, healthy_scan


def live_bounds(grid, now):
    """Nav2 rolling grids are axis aligned. A normal origin shift is harmless."""
    if grid is None or grid.header.frame_id != 'map' or not -.1 <= now-acquisition_time(grid) < 3.:
        return None
    m = grid.info
    q = m.origin.orientation
    if (not math.isfinite(m.resolution) or m.resolution <= 0 or len(grid.data) != m.width*m.height
            or max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w)-1)) >= 1e-6):
        return None
    x, y = m.origin.position.x, m.origin.position.y
    return x, y, x+m.width*m.resolution, y+m.height*m.resolution


def inside(bounds, x, y):
    return bounds is not None and bounds[0] <= x < bounds[2] and bounds[1] <= y < bounds[3]


async def plan_segments(node, guidance, window, position, plan_leg):
    points = guidance.points
    start = validate_point(position)
    window = list(window)
    path = None
    first_stamp = None
    pending, confirmed = set(), set()
    adjusted = {}
    node.planner_failure = "Waiting for a current costmap covering the route segment"
    for offset, index in enumerate(window):
        reference = points[index]
        previous = points[max(0, index-1)]
        checkpoint = index in guidance.checkpoints
        final = index == len(points)-1
        grid = node.global_map
        now = node.get_clock().now().nanoseconds / 1e9
        bounds = live_bounds(grid, now)
        if not (inside(bounds, start['x'], start['y']) and inside(bounds, reference['x'], reference['y'])):
            return None
        if first_stamp is None:
            first_stamp = acquisition_time(grid)
        point = reference if checkpoint or final else free_via_point(reference, grid)
        heading = math.atan2(point['y']-previous['y'], point['x']-previous['x'])
        leg, status = await plan_leg(start, point, heading)
        if leg is not None:
            end = leg.poses[-1].pose.position
            target = {'x': end.x, 'y': end.y}
            if not final:
                minimum = min(node.config.get('controller_goal_tolerance_m', .5),
                              distance(reference, position)/2)
                if checkpoint:
                    minimum = .05
                    allowance = max(guidance.checkpoint_tolerance/2,
                                    node.config.get('planner_tolerance_m', .2)+.05)
                    if distance(target, reference) > allowance:
                        leg = None
                forward = ((end.x-start['x'])*(reference['x']-previous['x'])
                           + (end.y-start['y'])*(reference['y']-previous['y']))
                if distance(target, position) <= minimum or (index not in guidance.bends and forward <= 0):
                    leg = None
        if leg is None:
            if checkpoint:
                node.planner_failure = f"Required boundary {index} has no path"
                return None
            now = node.get_clock().now().nanoseconds / 1e9
            scan = node.scan
            # Only a current laser return and a successful bypass can confirm a skip.
            if (not final and len(window) < 12 and distance(points[index+1], position) <= 6.
                    and scan is not None and healthy_scan(scan, now, node.config['sensor_timeout_s'])
                    and observed_obstacle(reference, node.global_map, position, now, scan=scan)):
                if offset+1 == len(window) or index+1 < window[offset+1]:
                    window.insert(offset+1, index+1)
                pending.add(index)
                continue
            if (index not in guidance.bends and offset+1 < len(window)
                    and distance(points[window[offset+1]], start) <= 4.1):
                continue
            node.planner_failure = f"No advancing path at via {index}, planner status {status}"
            if path is None:
                return None
            break  # Retry the unreachable tail from closer up.

        if path is None:
            path = leg
        else:
            path.poses.extend(leg.poses[1:])
        start = target  # NavFn can finish within tolerance of the requested via.
        adjusted[index] = target if point != reference else None
        confirmed.update(pending)
        pending.clear()

    # Validate the actual detour against the latest window before committing progress.
    grid = node.global_map
    now = node.get_clock().now().nanoseconds / 1e9
    bounds = live_bounds(grid, now)
    if (path is None or not -.1 <= now-first_stamp < 3.
            or any(not inside(bounds, p.pose.position.x, p.pose.position.y) for p in path.poses)):
        return None
    for index, target in adjusted.items():
        if target is None:
            guidance.adjusted.pop(index, None)
        else:
            guidance.adjusted[index] = target
    for index in sorted(confirmed - guidance.skipped):
        if hasattr(node, 'record_event'):
            node.record_event('skip', index=index, x=points[index]['x'], y=points[index]['y'])
    guidance.skipped.update(confirmed)
    node.planner_failure = None
    for a, b in zip(path.poses, path.poses[1:]):
        angle = math.atan2(b.pose.position.y-a.pose.position.y, b.pose.position.x-a.pose.position.x)
        a.pose.orientation.z, a.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
    return path
