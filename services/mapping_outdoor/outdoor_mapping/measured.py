# SPDX-License-Identifier: MulanPSL-2.0
"""Plan on confirmed survey edges and retain every gait boundary."""
import math

from .locomotion import road_gait, stored_profile
from .network import _intersection
from .routing import plan_route, snap
from .track import distance, projection


def _check_connector(start, entry, roads, blocked):
    # An off-road connector is not a graph edge: filter it explicitly as well.
    if distance(start, entry) <= 1e-6:
        return
    for road in roads:
        if road['id'] not in blocked:
            continue
        points = road['points']
        for a, b in zip(points, points[1:]):
            hit = _intersection(start, entry, a, b)
            if hit and distance(hit, entry) > 1e-6:
                raise ValueError('Approach crosses a closed or unsupported road')
            # Parallel/collinear segments are not returned by _intersection.
            if (projection(start, [a, b])['distance_m'] <= 1e-6 or any(
                    distance(v, entry) > 1e-6 and projection(v, [start, entry])['distance_m'] <= 1e-6
                    for v in (a, b))):
                raise ValueError('Approach overlaps a closed or unsupported road')


def plan(value, start, goal, blocked, *, body=None, supported=None):
    network = value['network']
    source = stored_profile(value)
    body = stored_profile(body) if body is not None else source
    wheeled = body['locomotion_mode'] == 'wheeled'
    if wheeled:
        supported = {'flat', 'wheeled'}
    elif supported is None:
        supported = body['gait_code_map'].values()
    allowed = set(supported) & ({'flat', 'wheeled'} if wheeled else {'flat', 'stairs'})
    roads = {r['id']: r for r in network['roads']}
    labels = {rid: road_gait(road, source) for rid, road in roads.items()}
    unsupported = {rid for rid, label in labels.items() if label not in allowed}
    if unsupported == set(roads):
        raise ValueError('Incompatible route: no measured road supports this body')
    blocked = set(blocked) | unsupported
    if snap(network, goal)['distance_m'] > 2.:
        raise ValueError('Select a goal within 2 m of a measured road')
    entry = snap(network, start)
    approach_start = None
    if entry['distance_m'] > 2.:
        if entry['road_id'] in blocked:
            raise ValueError('Approach would bypass a closed or unsupported road')
        flat = {**network, 'roads': [r for rid, r in roads.items()
                if labels[rid] in ('flat', 'wheeled') and rid not in blocked]}
        if not flat['roads']:
            raise ValueError('No open flat road is available for a sensor-checked approach')
        entry = snap(flat, start)
        approach_start, start = dict(start), entry['point']
    elif entry['road_id'] in unsupported:
        alternative = snap(network, start, blocked)
        if distance(entry['point'], alternative['point']) > 1e-6:
            raise ValueError('Start lies on an unsupported road')
    route = plan_route(network, start, goal, blocked)
    _check_connector(approach_start or start, route['start'], roads.values(), blocked)
    intervals, offset = [], 0.
    for a, b, rid in zip(route["reference_path"], route["reference_path"][1:], route["segment_roads"]):
        length = math.hypot(b["x"]-a["x"], b["y"]-a["y"])
        if length < 1e-9:
            continue
        road = roads[rid]
        info = {"road_id": rid, "gait": labels[rid], "grade": road.get("grade", "unknown"),
                "low_accuracy": road.get("low_accuracy", False), "sources": road.get("sources", [])}
        if intervals and all(intervals[-1][k] == v for k, v in info.items()):
            intervals[-1]["end_m"] = offset+length
        else:
            intervals.append({**info, "start_m": offset, "end_m": offset+length})
        offset += length
    approach = None
    if approach_start is not None:
        if intervals and intervals[0]["gait"] not in ("flat", "wheeled"):
            raise ValueError("The approach must enter a flat road, away from stairs")
        if any(i["gait"] == "stairs" and i["start_m"] < 1. for i in intervals):
            raise ValueError("The road entry is too close to a stairs boundary")
        length = math.hypot(approach_start["x"]-route["start"]["x"],
                            approach_start["y"]-route["start"]["y"])
        approach = {"start": approach_start, "entry": route["start"], "length_m": length,
                    "requires_sensor_validation": True}
        for interval in intervals:
            interval["start_m"] += length
            interval["end_m"] += length
        intervals.insert(0, {"start_m": 0., "end_m": length, "road_id": None,
            "gait": "flat", "grade": "unknown", "low_accuracy": False,
            "sources": [], "source_kind": "sensor_approach", "requires_sensor_validation": True})
        route.update(start=approach_start, reference_path=[approach_start, *route["reference_path"]],
                     segment_roads=[None, *route["segment_roads"]], length_m=route["length_m"]+length)
    if len(route["reference_path"]) > 65536:
        raise ValueError("Reference exceeds 65536 points; split the route")
    return {**route, "approach": approach, "quality_intervals": intervals if wheeled else [],
            "intervals": [] if wheeled else intervals,
            "gait_annotations_available": bool(intervals) and not wheeled,
            "low_accuracy": any(i["low_accuracy"] for i in intervals),
            "planner": "measured_network", "planning_policy": {"mode": "measured_network",
                "reference_role": "ordered_hint_pool", "tracking_required": False,
                "hint_spacing_min_m": 6.0, "preserve_corners": True,
                "intermediate_arrival_side_m": 3.0}}
