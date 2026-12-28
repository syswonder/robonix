"""Local self-contained preview of actual planner paths on the mapper's grid."""

import base64
import json
import struct
from html import escape
from pathlib import Path
from urllib.request import ProxyHandler, build_opener

import indoor_zh as zh


def write_preview(log, fetch):
    """Use the first finished preview only. Never send a goal from a report."""
    log = Path(log).resolve()
    stops = []
    for line in log.read_text(encoding="utf-8").splitlines():
        item = json.loads(line)
        if item["event"] == "waypoint":
            waypoint = item
        if item["event"] == "plan":
            stops.append((waypoint, item))
        if item["event"] == "preview_complete":
            break
    else:
        raise ValueError("No completed route preview")
    before = fetch()
    with build_opener(ProxyHandler({})).open(
        "http://127.0.0.1:8091/api/map.png", timeout=3
    ) as response:
        image = response.read()
    grid = fetch()
    # A PNG has no map ID. Check the snapshots on both sides of the request.
    keys = (
        "map_id",
        "generation",
        "resolution",
        "origin_x",
        "origin_y",
        "width",
        "height",
        "navigation_grid",
    )
    if any(before.get(k) != grid.get(k) for k in keys):
        raise ValueError("The map changed during preview. Plan again.")
    page = render(grid, image, stops)
    dest = log.with_name("route.html")
    dest.write_text(page, encoding="utf-8")
    print(
        zh.PREVIEW_SUMMARY.format(len(stops), sum((p['length_m'] for (_, p) in stops)), dest.as_uri()),
        flush=True,
    )


def render(grid, image, stops):
    w, h = grid["width"], grid["height"]
    # Mapping's WebUI enlarges small grids using integer nearest-neighbour
    # scaling. Project paths in the original grid frame, just as the UI does.
    png_scale = max(1, min(4, 700 // max(1, w)))
    if (
        len(image) < 24
        or image[:8] != b"\x89PNG\r\n\x1a\n"
        or struct.unpack(">II", image[16:24]) not in ((w, h), (w * png_scale, h * png_scale))
        or (grid.get("checkpoint_restore") or {}).get("preview")
        or any(
            s["map_id"] != grid["map_id"]
            or s["generation"] != grid["generation"]
            or s.get("revision") != (grid.get("navigation_grid") or {}).get("revision")
            for s, _ in stops
        )
    ):
        raise ValueError("The map changed during preview. Plan again.")
    size = max(w, h)
    radius = 0.017 * size

    def screen(pos):
        x, y = pos[:2]
        return (
            (x - grid["origin_x"]) / grid["resolution"],
            h - (y - grid["origin_y"]) / grid["resolution"],
        )

    def dot(pos, label, color):
        x, y = screen(pos)
        return f'<g transform="translate({x:.2f} {y:.2f})"><circle r="{radius}" fill="{color}" stroke="white" stroke-width="{radius / 7}"/><text y="{radius * 0.35}" text-anchor="middle" fill="white" font-size="{radius}" font-weight="700">{label}</text></g>'

    segments = []
    dots = [dot(stops[0][1]["path_xy"][0], "S", "#087367")]
    rows = []
    total = 0.0
    for index, (stop, plan) in enumerate(stops, 1):
        total += plan["length_m"]
        points = " ".join("%.2f,%.2f" % screen(xy) for xy in plan["path_xy"])
        segments.append(f'<polyline points="{points}" stroke-width="{size * 0.006}"/>')
        dots.append(dot(stop["goal"], index, "#2444ae"))
        prefix = zh.VIA_LABEL if stop.get("via") else ""
        rows.append(
            f'<li><button type="button"><b>{index}</b><span>{prefix}{escape(stop["name"])}</span><small>{plan["length_m"]:.2f} m</small></button></li>'
        )
    margin = radius * 1.6
    data = base64.b64encode(image).decode("ascii")
    template = Path(__file__).with_name("preview_zh.html").read_text(encoding="utf-8")
    return template.format(
        map_id=escape(grid["map_id"]), total=total, offset=-margin,
        box_width=w + 2 * margin, box_height=h + 2 * margin,
        w=w, h=h, data=data, drawing="".join(segments + dots),
        count=len(stops), rows="".join(rows),
    )
