"""Binary image -> XYZ drawing waypoints.

Waypoint format: ``[(x_mm, y_mm, z_mm), ...]``, where z directly encodes pen state:
``z_down`` = pen down, ``z_up`` = pen up. Points are sent by the skill as point-by-point MCS ``move``
calls to the hdu_cass_plc primitive (the primitive protocol internally encodes coordinates as int32 ×1000).

Strategy: marching-squares extracts ink **boundary contours**, Douglas-Peucker simplifies them,
then they are drawn in nearest-neighbour order.
(The old raster row-scan approach was removed: line art was cut into many short runs, requiring too many pen lifts and extremely slow.)

Unit conventions (consistent with the whole machine):
    - All trajectory coordinates are in **millimetres**, origin at the paper's lower-left corner, +X right, +Y up;
    - z directly encodes pen state: z_down (pen down), z_up (pen up); heights are passed in by the caller from
      ``config/plotter.yaml``;
    - This module is always in millimetres internally and performs no metre/millimetre conversion.

Contour = the outer boundary of the ink, so drawing a line with width yields "two lines, one on each side" (outline effect);
for single-line text use the plot skill's write tool.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------
@dataclass
class PlotConfig:
    pixel_to_mm: float = 0.1          # World distance per pixel (mm)
    offset_x: float = 0.0             # World coordinate origin offset (mm)
    offset_y: float = 0.0
    z_up: float = 0.0                # Pen-up height (mm): passed in by the caller from config/plotter.yaml
    z_down: float = 0.0              # Pen-down height (mm): pressed against the paper
    flip_x: bool = False
    flip_y: bool = False              # Image row maps to +y by default
    # Contour simplification tolerance (pixels): Douglas-Peucker, 0 = no simplification
    simplify_px: float = 1.5


def _pixel_to_world(col: float, row: float, cfg: PlotConfig) -> tuple[float, float]:
    x = col * cfg.pixel_to_mm + cfg.offset_x
    y = row * cfg.pixel_to_mm + cfg.offset_y
    if cfg.flip_x:
        x = -x
    if cfg.flip_y:
        y = -y
    return x, y


def _pt(col: int, row: int, z: float, cfg: PlotConfig) -> tuple[float, float, float]:
    x, y = _pixel_to_world(col + 0.5, row + 0.5, cfg)
    return x, y, z


# ---------------------------------------------------------------------------
# outline strategy (marching squares)
# ---------------------------------------------------------------------------
# Edge numbering: 0 = bottom midpoint, 1 = right midpoint, 2 = top midpoint, 3 = left midpoint
# Corner numbering: bit0 = top-left, bit1 = top-right, bit2 = bottom-right, bit3 = bottom-left
_EDGE_TABLE = [
    [],                        # 0  all outside
    [(3, 2)],                  # 1  top-left
    [(2, 1)],                  # 2  top-right
    [(3, 1)],                  # 3  top two cells
    [(1, 0)],                  # 4  bottom-right
    [(3, 2), (1, 0)],          # 5  saddle
    [(2, 0)],                  # 6  right two cells
    [(3, 0)],                  # 7  bottom-left outside
    [(0, 3)],                  # 8  bottom-left
    [(2, 0)],                  # 9  left two cells
    [(2, 1), (0, 3)],          # 10 saddle
    [(0, 1)],                  # 11 bottom-right outside
    [(1, 3)],                  # 12 bottom two cells
    [(1, 2)],                  # 13 top-right outside
    [(2, 3)],                  # 14 top-left outside
    [],                        # 15 all inside
]


def _vertex(edge: int, x0: float, y0: float) -> tuple[float, float]:
    # Row index increases downward: the "bottom edge" is at y0+1 and the "top edge" at y0
    # Edges: 0 = bottom, 1 = right, 2 = top, 3 = left
    if edge == 0:
        return x0 + 0.5, y0 + 1.0
    if edge == 1:
        return x0 + 1.0, y0 + 0.5
    if edge == 2:
        return x0 + 0.5, y0
    return x0, y0 + 0.5


def _marching_squares_segments(binary: np.ndarray) -> list[list[tuple[float, float]]]:
    """Run marching squares on a binary image and return all contour segments (each segment has two vertices)."""
    rows, cols = binary.shape
    segments: list[list[tuple[float, float]]] = []
    for r in range(rows - 1):
        for c in range(cols - 1):
            idx = 0
            if binary[r, c]:
                idx |= 1
            if binary[r, c + 1]:
                idx |= 2
            if binary[r + 1, c + 1]:
                idx |= 4
            if binary[r + 1, c]:
                idx |= 8
            for e0, e1 in _EDGE_TABLE[idx]:
                segments.append([_vertex(e0, c, r), _vertex(e1, c, r)])
    return segments


def _segments_to_polylines(
    segments: list[list[tuple[float, float]]],
) -> list[list[tuple[float, float]]]:
    """Join unordered segments into polylines by matching endpoints (endpoint hash index, O(n))."""
    def key(p):
        return (round(float(p[0]), 6), round(float(p[1]), 6))

    adj: dict = {}
    for i, (a, b) in enumerate(segments):
        ka, kb = key(a), key(b)
        adj.setdefault(ka, []).append((i, kb))
        adj.setdefault(kb, []).append((i, ka))

    used = [False] * len(segments)
    polylines: list[list[tuple[float, float]]] = []
    for i0 in range(len(segments)):
        if used[i0]:
            continue
        used[i0] = True
        poly = [key(segments[i0][0]), key(segments[i0][1])]
        for at_tail in (True, False):
            while True:
                cur = poly[-1] if at_tail else poly[0]
                nxt = None
                for j, other in adj.get(cur, ()):
                    if not used[j]:
                        used[j] = True
                        nxt = other
                        break
                if nxt is None:
                    break
                if at_tail:
                    poly.append(nxt)
                else:
                    poly.insert(0, nxt)
        polylines.append(poly)
    return polylines


def _close(a: tuple[float, float], b: tuple[float, float], eps: float) -> bool:
    return abs(a[0] - b[0]) < eps and abs(a[1] - b[1]) < eps


def _rdp(points: list[tuple[float, float]], tol: float) -> list[tuple[float, float]]:
    """Douglas-Peucker polyline simplification (iterative implementation to avoid deep recursion)."""
    n = len(points)
    if n < 3 or tol <= 0:
        return points
    tol2 = tol * tol
    keep = [False] * n
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        ax, ay = points[i]
        bx, by = points[j]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        far, far_d = -1, -1.0
        for k in range(i + 1, j):
            px, py = points[k]
            if seg2 == 0.0:
                d2 = (px - ax) ** 2 + (py - ay) ** 2
            else:
                t = ((px - ax) * dx + (py - ay) * dy) / seg2
                t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
                d2 = (px - (ax + t * dx)) ** 2 + (py - (ay + t * dy)) ** 2
            if d2 > far_d:
                far_d, far = d2, k
        if far_d > tol2:
            keep[far] = True
            stack.append((i, far))
            stack.append((far, j))
    return [p for p, k in zip(points, keep) if k]


def _simplify_loop(poly: list[tuple[float, float]], tol: float) -> list[tuple[float, float]]:
    """Simplify a closed polyline; returns it unchanged when tol <= 0."""
    if tol <= 0 or len(poly) <= 4:
        return poly
    closed = _close(poly[0], poly[-1], 1e-9)
    body = poly[:-1] if closed else poly
    simple = _rdp(body, tol)
    if closed and simple:
        simple = simple + [simple[0]]
    return simple


def _order_polylines(
    world: list[list[tuple[float, float]]],
) -> list[list[tuple[float, float]]]:
    """Greedy nearest-neighbour ordering that may reverse a polyline.

    Comparing only the previous endpoint with the *start* of every
    remaining polyline (the old behaviour) can pick a contour whose end is
    much closer, and it can never traverse a contour in the cheaper
    direction. Both endpoints are considered here and a contour is
    reversed when its end is the nearer entry point. This reduces pen-up
    travel and, more importantly, avoids dragging the pen across the
    drawing when the lift is imperfect.
    """
    if not world:
        return []
    ordered: list[list[tuple[float, float]]] = []
    current = world.pop(0)
    ordered.append(current)
    while world:
        end = current[-1]
        best_index = 0
        best_distance = _dist2(end, world[0][0])
        best_reverse = False
        for index, poly in enumerate(world):
            d_start = _dist2(end, poly[0])
            d_end = _dist2(end, poly[-1])
            if d_start <= d_end:
                distance, reverse = d_start, False
            else:
                distance, reverse = d_end, True
            if distance < best_distance:
                best_index, best_distance, best_reverse = index, distance, reverse
        current = world.pop(best_index)
        if best_reverse:
            current = list(reversed(current))
        ordered.append(current)
    return ordered


def outline_waypoints(binary: np.ndarray, cfg: PlotConfig) -> list[tuple[float, float, float]]:
    """Extract outer contours, sort them by nearest neighbour, simplify, and draw each contour with the pen down."""
    segments = _marching_squares_segments(binary)
    polylines = _segments_to_polylines(segments)
    if not polylines:
        return []

    # Convert each polyline to a sequence of (x_mm, y_mm) points
    world = [
        [_pixel_to_world(px, py, cfg) for px, py in poly]
        for poly in polylines
    ]

    ordered = _order_polylines(world)

    tol = cfg.simplify_px * cfg.pixel_to_mm
    points: list[tuple[float, float, float]] = []
    for poly in ordered:
        poly = _simplify_loop(poly, tol)
        if len(poly) < 2:
            continue
        x0, y0 = poly[0]
        last_x, last_y = poly[-1]
        points.append((x0, y0, cfg.z_up))
        points.append((x0, y0, cfg.z_down))
        for x, y in poly[1:]:
            points.append((x, y, cfg.z_down))
        # An open contour (ink clipped by the image border) must stop where
        # it ends. Returning to poly[0] here used to draw a straight chord
        # across the artwork that is not present in the image. Closed
        # loops already end at their start, so this is also the start there.
        points.append((last_x, last_y, cfg.z_up))
    return points


def _dist2(a: tuple[float, float], b: tuple[float, float]) -> float:
    return (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# Paper fitting: image -> PlotConfig parameters
# ---------------------------------------------------------------------------
def fit_to_paper(
    img_w_px: int,
    img_h_px: int,
    paper_w_mm: float,
    paper_h_mm: float,
    margin_mm: float = 5.0,
    width_mm: float | None = None,
    height_mm: float | None = None,
    fill: float = 0.8,
) -> tuple[float, float, float, float, float]:
    """Convert an image into the five parameters PlotConfig needs; the image is **scaled proportionally and centred**.

    Returns (pixel_to_mm, offset_x_mm, offset_y_mm, draw_w_mm, draw_h_mm).

    Rules:
        - Position: always centred, centre = (paper_w/2, paper_h/2);
        - Aspect ratio: always the original ratio of the input image, never stretched;
        - Size: if width_mm/height_mm is given, scale proportionally to fit that box; if neither is given, fit into
          the (paper * fill) box, which covers 80% of the paper by default;
        - Fallback: in all cases stay within the usable area (paper - 2*margin).

    Typical usage::

        scale, ox, oy, w, h = fit_to_paper(
            bin.shape[1], bin.shape[0], paper_w_mm=paper_w, paper_h_mm=paper_h
        )
        cfg = PlotConfig(pixel_to_mm=scale, offset_x=ox, offset_y=oy)
        points = to_waypoints(bin, cfg)
    """
    usable_w = paper_w_mm - 2.0 * margin_mm
    usable_h = paper_h_mm - 2.0 * margin_mm
    if usable_w <= 0 or usable_h <= 0:
        raise ValueError("Margin is too large; the paper has no usable area")

    if width_mm or height_mm:
        box_w = float(width_mm) if width_mm else usable_w
        box_h = float(height_mm) if height_mm else usable_h
    else:
        box_w = min(paper_w_mm * fill, usable_w)
        box_h = min(paper_h_mm * fill, usable_h)

    # Uniform scale: determined only by the image's own aspect ratio
    scale = min(box_w / img_w_px, box_h / img_h_px)
    scale = min(scale, usable_w / img_w_px, usable_h / img_h_px)

    draw_w = img_w_px * scale
    draw_h = img_h_px * scale
    offset_x = (paper_w_mm - draw_w) / 2.0
    offset_y = (paper_h_mm - draw_h) / 2.0
    return scale, offset_x, offset_y, draw_w, draw_h


def to_waypoints(
    binary: np.ndarray, cfg: PlotConfig | None = None
) -> list[tuple[float, float, float]]:
    """Binary image -> trajectory points (the only strategy: fine contour tracing)."""
    return outline_waypoints(binary, cfg or PlotConfig())
