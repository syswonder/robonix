# SPDX-License-Identifier: MulanPSL-2.0
"""Fit ordered coordinates; timestamps only identify acquisition outages."""
import math
from statistics import median

PARAMETERS = {
    "hampel_window": 11,
    "hampel_min_threshold_m": 0.5,
    "hampel_sigma": 3,
    "max_gap_s": 2,
    "smoothing_weights": [1, 4, 6, 4, 1],
    "max_smoothing_displacement_m": 0.3,
    "turn_degrees": 25,
    "resample_spacing_m": 0.5,
    "preserve_resampled_turns": True,
    "simplification_tolerance_m": 0.15,
}

def distance(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def center(points):
    return {axis: median(p[axis] for p in points) for axis in ("x", "y")}


def smooth(points):
    result = []
    for i, point in enumerate(points):
        if i < 2 or i >= len(points) - 2 or point.get("stationary"):
            result.append(dict(point))
            continue
        a, b = points[i - 2], points[i + 2]
        u = (point["x"] - a["x"], point["y"] - a["y"])
        v = (b["x"] - point["x"], b["y"] - point["y"])
        lengths = math.hypot(*u) * math.hypot(*v)
        angle = (
            math.degrees(
                math.acos(max(-1, min(1, (u[0] * v[0] + u[1] * v[1]) / lengths)))
            )
            if lengths
            else 0
        )
        if angle >= PARAMETERS["turn_degrees"]:
            result.append(dict(point))
            continue
        candidate = {
            axis: sum(
                weight * points[i + j - 2][axis]
                for j, weight in enumerate(PARAMETERS["smoothing_weights"])
            )
            / 16
            for axis in ("x", "y")
        }
        shift = distance(candidate, point)
        ratio = (
            min(1, PARAMETERS["max_smoothing_displacement_m"] / shift) if shift else 1
        )
        result.append(
            {
                **point,
                **{
                    axis: point[axis] + ratio * (candidate[axis] - point[axis])
                    for axis in ("x", "y")
                },
            }
        )
    return result


def filter_track(points):
    rejected, usable = [], []
    half_window = PARAMETERS["hampel_window"] // 2
    for i, point in enumerate(points):
        if point["quality"] not in (2, 4, 5):
            rejected.append(
                {
                    "index": point["index"],
                    "utc": point["utc"],
                    "reason": "unusable_position_quality",
                }
            )
            continue
        window = points[max(0, i - half_window) : i + half_window + 1]
        mid = center(window)
        residuals = [distance(p, mid) for p in window]
        mad = median(abs(r - median(residuals)) for r in residuals)
        threshold = max(
            PARAMETERS["hampel_min_threshold_m"],
            PARAMETERS["hampel_sigma"] * 1.4826 * mad,
        )
        # An isolated excursion returns to its local neighborhood. Preserve
        # corners and sustained displacement; neither needs a speed estimate.
        spike = False
        if 0 < i < len(points) - 1:
            before, after = points[i - 1], points[i + 1]
            spike = (
                distance(point, mid) > threshold
                and min(distance(before, point), distance(point, after)) > threshold
                and distance(before, after) <= threshold
            )
        if spike:
            rejected.append(
                {
                    "index": point["index"],
                    "utc": point["utc"],
                    "reason": "isolated_hampel_jump",
                }
            )
        else:
            usable.append(point)
    gaps = []
    unavailable = {p["index"] for p in points if p["quality"] not in (2, 4, 5)}

    def elapsed(a, b):
        return b.get("pose_stamp_s", b["time_s"]) - a.get("pose_stamp_s", a["time_s"])

    def interrupted(a, b):
        return (
            elapsed(a, b) > PARAMETERS["max_gap_s"]
            or any(a["index"] < i < b["index"] for i in unavailable)
        )

    for a, b in zip(usable, usable[1:]):
        if interrupted(a, b):
            gaps.append(
                {
                    "from_utc": a["utc"],
                    "to_utc": b["utc"],
                    "duration_s": elapsed(a, b),
                    "distance_m": distance(a, b),
                    "reason": "gap_or_discontinuity",
                }
            )
    chunks, chunk = [], []
    for point in usable:
        if chunk:
            if interrupted(chunk[-1], point):
                chunks.append(chunk)
                chunk = []
        chunk.append(point)
    if chunk:
        chunks.append(chunk)
    filtered = [smooth(chunk) for chunk in chunks]
    original = {p["index"]: p for p in usable}
    return filtered, {
        "rejected": rejected,
        "gaps": gaps,
        "max_nonstationary_filter_shift_m": max(
            (
                distance(p, original[p["index"]])
                for line in filtered
                for p in line
                if not p.get("stationary")
            ),
            default=0,
        ),
        "raw_polyline_length_m": sum(
            distance(a, b) for a, b in zip(points, points[1:])
        ),
        "filtered_point_count": sum(map(len, filtered)),
    }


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


def resample(points, spacing=None):
    spacing = PARAMETERS["resample_spacing_m"] if spacing is None else spacing
    result = [{axis: points[0][axis] for axis in ("x", "y")}]
    next_offset, offset = spacing, 0
    for i, (a, b) in enumerate(zip(points, points[1:])):
        length = distance(a, b)
        while length and next_offset < offset + length:
            t = (next_offset - offset) / length
            result.append(
                {axis: a[axis] + t * (b[axis] - a[axis]) for axis in ("x", "y")}
            )
            next_offset += spacing
        offset += length
        if PARAMETERS["preserve_resampled_turns"] and i + 2 < len(points):
            c = points[i + 2]
            u = (b["x"] - a["x"], b["y"] - a["y"])
            v = (c["x"] - b["x"], c["y"] - b["y"])
            norm = math.hypot(*u) * math.hypot(*v)
            angle = (
                math.degrees(
                    math.acos(max(-1, min(1, (u[0] * v[0] + u[1] * v[1]) / norm)))
                )
                if norm
                else 0
            )
            if angle >= PARAMETERS["turn_degrees"] and distance(result[-1], b) > 1e-9:
                result.append({axis: b[axis] for axis in ("x", "y")})
    end = {axis: points[-1][axis] for axis in ("x", "y")}
    if distance(result[-1], end) > 1e-9:
        result.append(end)
    return result


def simplify(points, tolerance=None):
    tolerance = (
        PARAMETERS["simplification_tolerance_m"] if tolerance is None else tolerance
    )
    if len(points) <= 2:
        return points
    ranked = [
        (projection(p, [points[0], points[-1]])["distance_m"], i)
        for i, p in enumerate(points[1:-1], 1)
    ]
    deviation, index = max(ranked)
    if deviation <= tolerance:
        return [points[0], points[-1]]
    return simplify(points[: index + 1], tolerance)[:-1] + simplify(
        points[index:], tolerance
    )
