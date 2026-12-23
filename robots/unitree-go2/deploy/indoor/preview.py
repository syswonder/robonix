"""Local self-contained preview of actual planner paths on the mapper's grid."""

import base64
import json
import struct
from html import escape
from pathlib import Path
from urllib.request import ProxyHandler, build_opener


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
        f"路线预览 · {len(stops)} 个目标 · {sum(p['length_m'] for _, p in stops):.2f} m · {dest.as_uri()}",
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
        prefix = "途经 · " if stop.get("via") else ""
        rows.append(
            f'<li><button type="button"><b>{index}</b><span>{prefix}{escape(stop["name"])}</span><small>{plan["length_m"]:.2f} m</small></button></li>'
        )
    margin = radius * 1.6
    data = base64.b64encode(image).decode("ascii")
    return f'''<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Go2 · 多点路线预览</title>
<style>
*{{box-sizing:border-box}}body{{margin:0;padding:4vw;background:#f1f4fa;color:#192848;font-family:system-ui,sans-serif}}
main{{max-width:1180px;margin:auto}}header{{font-weight:700;font-size:16px;color:#293a8e;letter-spacing:.04em}}
h1{{font-size:clamp(24px,3.5vw,42px);margin:12px 0 28px;line-height:1.3}}section{{display:grid;grid-template-columns: minmax(0,2fr) minmax(270px,1fr);background:white;border-radius:18px;overflow:hidden}}
figure{{margin:0;display:grid;align-items:center;padding:16px;background:#e2e7f0}}
svg{{width:100%;max-height:75vh}}image{{image-rendering:pixelated}}polyline{{fill:none;stroke:#365be1;stroke-linecap:round;stroke-linejoin:round}}
polyline.muted{{opacity:.23}}polyline.chosen{{stroke:#ed7500}}
aside{{padding:24px}}ul{{list-style:none;padding:0}}button{{border:0;background:white;width:100%;padding:12px 8px;display:flex;gap:12px;text-align:left;align-items:center;border-radius:9px;color:inherit;font:inherit;cursor:pointer}}
button:hover,button:focus,button[aria-pressed=true]{{background:#eff3ff}}span{{overflow-wrap:anywhere}}b{{background:#2444ae;color:white;border-radius:20px;text-align:center;min-width:24px;font-size:14px;line-height:24px}}
small{{margin-left:auto;white-space:nowrap;font-size:14px;font-variant-numeric:tabular-nums}}p{{color:#50617d;font-size:14px;line-height:1.7}}
@media(max-width:720px){{section{{grid-template-columns:1fr}}aside{{padding:18px}}}}
</style><main><header>Robonix &nbsp; / &nbsp; Go2 &nbsp; · &nbsp; {escape(grid["map_id"])}</header>
<h1>路线预览　{total:.2f} m</h1>
<section><figure><svg role="img" aria-label="地图与分段规划路径" viewBox="{-margin} {-margin} {w + 2 * margin} {h + 2 * margin}">
<image width="{w}" height="{h}" href="data:image/png;base64,{data}"/>{"".join(segments + dots)}</svg></figure>
<aside><strong>按顺序前往 {len(stops)} 个目标点</strong><p>S 为规划起点。点击目标点高亮该段路线，再次点击恢复全览。</p>
<ul>{"".join(rows)}</ul><p>图中蓝线由 Nav2 规划，长度为预估值。实际行走时会根据实时定位和障碍物重新规划。</p>
</aside></section></main>
<script>
const buttons = document.querySelectorAll('button'), lines = document.querySelectorAll('polyline');
let active = -1;
buttons.forEach((b,i)=>b.onclick=()=>{{
  active = active===i ? -1 : i;
  lines.forEach((line,j)=>{{
    line.classList.toggle('chosen',j===active);
    line.classList.toggle('muted',active!==-1 && active!==j);
    buttons[j].setAttribute('aria-pressed',String(active===j));
  }});
}});
</script></html>'''
