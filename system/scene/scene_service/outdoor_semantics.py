# SPDX-License-Identifier: MulanPSL-2.0
"""Resolve named outdoor map features to measured road geometry."""

import math

from .geometry import point_in_polygon, polygon_centroid


def targets(snapshot, annotations):
    result = {
        "annotation:" + item["annotation_id"]: {**item, "enabled": not item.get("stale", False)}
        for item in annotations if item["kind"] in ("poi", "region") and item["name"]
    }
    result.update({
        "road:" + road["id"]: {**road, "kind": "road", "enabled": True}
        for road in snapshot["network"]["roads"] if road.get("name")
    })
    return result


def road_points(road):
    return [(p["x"], p["y"]) for p in road["points"]]


def interpolate(a, b, t):
    return tuple(x + (y - x) * t for x, y in zip(a, b))


def midpoint(points):
    lengths = [math.dist(a, b) for a, b in zip(points, points[1:])]
    distance = sum(lengths) / 2
    for index, length in enumerate(lengths):
        if length and distance <= length:
            return interpolate(points[index], points[index + 1], distance / length)
        distance -= length
    return points[0] if points else None


def representative(target):
    if target["kind"] == "road":
        return midpoint(road_points(target))
    if target["kind"] == "region":
        return polygon_centroid(target["points"])
    return tuple(target["points"][0]) if target["points"] else None


def inside_road_midpoints(a, b, polygon):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    cuts = {0., 1.}
    for p, q in zip(polygon, polygon[1:] + polygon[:1]):
        ex, ey = q[0] - p[0], q[1] - p[1]
        denominator = dx * ey - dy * ex
        if denominator == 0:
            continue
        px, py = p[0] - ax, p[1] - ay
        t = (px * ey - py * ex) / denominator
        u = (px * dy - py * dx) / denominator
        if 0 < t < 1 and 0 <= u <= 1:
            cuts.add(t)
    ordered = sorted(cuts)
    for start, end in zip(ordered, ordered[1:]):
        point = interpolate(a, b, (start + end) / 2)
        if point_in_polygon(*point, polygon):
            yield point


def route_candidates(target, snapshot):
    if target["kind"] != "region":
        point = representative(target)
        return [point] if point is not None else []
    polygon = target["points"]
    center = polygon_centroid(polygon)
    candidates = set()
    for road in snapshot["network"]["roads"]:
        points = road_points(road)
        choices = (point for a, b in zip(points, points[1:]) if a != b
                   for point in inside_road_midpoints(a, b, polygon))
        choice = min(choices, key=lambda point: (math.dist(point, center), point), default=None)
        if choice is not None:
            candidates.add(choice)
    return sorted(candidates, key=lambda point: (math.dist(point, center), point))
