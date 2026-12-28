#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Replay a saved RTAB-Map database through RTAB-Map and report where the cost grows.

See docs/rtabmap-profiling.md.
"""
from __future__ import annotations

import argparse
import csv
import os
import re
import signal
import subprocess
import sys
import time
import uuid
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from mapping_rbnx.profiles import normalize_rtabmap_overrides  # noqa: E402

CHECKPOINTS = (100, 250, 500, 1000, 1500, 2000, 2500, 3000)
WINDOW = 200
# Stage columns, as sums of RTAB-Map's Timing/* statistics (ms).
STAGES = {
    "features_icp": ("Memory_update", "Neighbor_link_refining"),
    "loop_retrieval": ("Likelihood_computation", "Posterior_computation", "Hypotheses_creation",
                       "Hypotheses_validation", "Reactivation"),
    "graph": ("Map_optimization", "Proximity_by_space", "Proximity_by_space_search",
              "Proximity_by_space_visual", "Proximity_by_time"),
    "db_io": ("Emptying_trash", "Memory_cleanup", "Forgetting"),
    "total": ("Total",),
}
# rtabmap_ros reports the ROS-side costs of one iteration in the statistics of the next.
ROS_STAGES = {"conversion": "RtabmapROS/TimeMsgConversion/ms",
              "grid_update": "RtabmapROS/TimeUpdatingMaps/ms",
              "publish": "RtabmapROS/TimePublishing/ms"}
# The statistics a row is built from; an Info message carries a few hundred.
KEPT = {"Memory/Working_memory_size/", *ROS_STAGES.values(),
        *(f"Timing/{key}/ms" for keys in STAGES.values() for key in keys)}
COLUMNS = ("at", "nodes", "wm", "rss_mib", "db_mib", "grid_cells", "conversion", "features_icp",
           "loop_retrieval", "graph", "grid_update", "publish", "db_io", "total")
ROS = "/opt/ros/humble/lib"


def iteration_row(node_id: int, stats: dict[str, float], sample: dict) -> dict:
    """One table row. A statistic RTAB-Map did not report is a KeyError, not a zero."""
    stages = {stage: sum(stats[f"Timing/{key}/ms"] for key in keys) for stage, keys in STAGES.items()}
    return {"nodes": node_id, "wm": int(stats["Memory/Working_memory_size/"]), **sample, **stages}


def summarize(rows: list[dict]) -> list[dict]:
    """Mean of the last WINDOW iterations at each node checkpoint reached, plus the final window."""
    out = []
    marks = [(n, next((i for i, r in enumerate(rows) if r["nodes"] >= n), None)) for n in CHECKPOINTS]
    marks.append(("end", len(rows) - 1))
    for label, idx in marks:
        if idx is None:
            continue
        window = rows[max(0, idx - WINDOW + 1): idx + 1]
        mean = {}
        for column in (*STAGES, *ROS_STAGES):
            values = [r[column] for r in window if column in r]
            if values:
                mean[column] = sum(values) / len(values)
        out.append({**rows[idx], "at": label, **mean})
    return out


def markdown(table: list[dict], cpu_ms_per_iteration: float | None) -> str:
    lines = ["| " + " | ".join(COLUMNS) + " |", "|" + "---|" * len(COLUMNS)]
    for row in table:
        lines.append("| " + " | ".join(f"{row[c]:.1f}" if isinstance(row.get(c), float)
                                        else str(row.get(c, "")) for c in COLUMNS) + " |")
    cpu = ("not measured: the process samples span no iteration" if cpu_ms_per_iteration is None else
           f"{cpu_ms_per_iteration:.1f} ms (engine CPU time between the first and the last iteration, "
           "divided by the iterations between them)")
    return (f"Stage times are ms per iteration, mean of the last {WINDOW} iterations.\n"
            f"CPU per iteration: {cpu}.\n\n" + "\n".join(lines) + "\n")


def nearest(samples: list[tuple], keys):
    """For each of the ascending `keys`, the sample whose first field is closest to it."""
    i = 0
    for key in keys:
        while i + 1 < len(samples) and abs(samples[i + 1][0] - key) <= abs(samples[i][0] - key):
            i += 1
        yield samples[i]


def cpu_ms_per_iteration(first_ticks: int, last_ticks: int, iterations_between: int) -> float | None:
    """None when the two samples are not at least one iteration apart: there is no interval to divide."""
    if iterations_between < 1:
        return None
    return 1000 * (last_ticks - first_ticks) / os.sysconf("SC_CLK_TCK") / iterations_between


def write_outputs(out: Path, rows: list[dict], cpu_ms: float | None, note: str = "") -> None:
    """Write iterations.csv and summary.md, and print the summary."""
    columns = [c for c in ("t", *COLUMNS[1:]) if any(c in r for r in rows)]
    with (out / "iterations.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)
    (out / "summary.md").write_text(markdown(summarize(rows), cpu_ms) + note)
    print((out / "summary.md").read_text())


def _merged_params(params_file: str | None, overrides: list[str]) -> dict:
    """Parameters from a params file (flat, or a `ros2 param dump`) with KEY=VALUE overrides applied."""
    import yaml

    params = {}
    if params_file:
        params = yaml.safe_load(Path(params_file).read_text()) or {}
    nested = next(iter(params.values()), None)
    if isinstance(nested, dict) and "ros__parameters" in nested:
        params = nested["ros__parameters"]
    for item in overrides:
        key, separator, value = item.partition("=")
        if not separator:
            raise SystemExit(f"-p expects KEY=VALUE, got {item!r}")
        # RTAB-Map's own parameters are strings: keep what was typed.
        params[key] = value if "/" in key else yaml.safe_load(value)
    return normalize_rtabmap_overrides(
        {k: v for k, v in params.items() if k not in ("database_path", "use_sim_time", "qos_overrides")})


def _quoted_params(params: dict) -> str:
    """`params` as a ROS params file. ROS parses an unquoted 1e-4 as a double, so strings are quoted."""
    import yaml

    class Dumper(yaml.SafeDumper):
        pass

    Dumper.add_representer(str, lambda d, s: d.represent_scalar("tag:yaml.org,2002:str", s, style="'"))
    return yaml.dump({"/**": {"ros__parameters": params}}, Dumper=Dumper)


def _proc(pid: int) -> tuple[int, int, int] | None:
    """RSS (kB), user+system CPU (clock ticks) and thread count of a process."""
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        status = Path(f"/proc/{pid}/status").read_text()
    except OSError:
        return None
    value = {}
    for line in status.splitlines():
        key, _, rest = line.partition(":")
        if key in ("VmRSS", "Threads"):
            value[key] = int(rest.split()[0])
    if "VmRSS" not in value:  # exited but not yet reaped
        return None
    return value["VmRSS"], int(fields[11]) + int(fields[12]), value["Threads"]


def replay_rows(infos: list[tuple], samples: list[tuple]) -> list[dict]:
    """One row per replayed iteration, from its Info statistics and the process sample nearest in time.

    `infos` are (time, node id, statistics); `samples` are (time, RSS kB, CPU ticks, threads,
    database bytes, grid cells).
    """
    rows = []
    for i, ((t, ref_id, stats), s) in enumerate(zip(infos, nearest(samples, (info[0] for info in infos)))):
        row = {"t": t, **iteration_row(ref_id, stats, {
            "rss_mib": s[1] // 1024, "db_mib": s[4] // (1 << 20), "grid_cells": s[5]})}
        if i + 1 < len(infos):
            row.update({column: infos[i + 1][2][key] for column, key in ROS_STAGES.items()})
        rows.append(row)
    return rows


def run(args, out: Path, params: dict) -> None:
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rtabmap_msgs.msg import Info

    db = out / "rtabmap.db"
    rclpy.init()
    # A name of its own, so that the check below cannot take another node for this one.
    node = rclpy.create_node(f"profile_rtabmap_{uuid.uuid4().hex[:12]}")
    infos, grid, samples, children = [], {"cells": 0}, [], []
    try:
        time.sleep(3)
        others = node.get_node_names_and_namespaces()
        if (node.get_name(), node.get_namespace()) in others:
            others.remove((node.get_name(), node.get_namespace()))
        if others:
            # The player publishes odometry, scans and TF: they must not reach a robot. Hidden nodes,
            # whose names start with an underscore, are nodes too.
            raise SystemExit(f"other ROS nodes share this graph ({', '.join(sorted(n for n, _ in others)[:5])}); "
                             "run with --network none or an unused ROS_DOMAIN_ID")
        # Reliable QoS: best-effort large depth images lose fragments and drop whole frames on replay.
        rtabmap = subprocess.Popen(
            [f"{ROS}/rtabmap_slam/rtabmap", "--delete_db_on_start", "--ros-args", "-r", "__ns:=/rtabmap",
             "--params-file", str(out / "parameters.yaml"), "-p", "use_sim_time:=false",
             "-p", f"database_path:={db}",
             "-p", "qos_image:=1", "-p", "qos_camera_info:=1", "-p", "qos_scan:=1",
             "-r", "rgb/image:=/rgb/image", "-r", "depth/image:=/depth/image",
             "-r", "rgb/camera_info:=/rgb/camera_info", "-r", "scan:=/scan",
             "-r", "scan_cloud:=/scan_cloud", "-r", "odom:=/odom"],
            stdout=(out / "rtabmap.log").open("w"), stderr=subprocess.STDOUT)
        children.append(rtabmap)
        node.create_subscription(Info, "/rtabmap/info", lambda m: infos.append(
            (time.time(), m.ref_id,
             {key: value for key, value in zip(m.stats_keys, m.stats_values) if key in KEPT})), 1000)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/rtabmap/map",
                                 lambda m: grid.update(cells=m.info.width * m.info.height), latched)
        time.sleep(5)
        # The player publishes TF under its own frame names unless told the ones RTAB-Map was given.
        # An empty odom_frame_id means odometry comes from the topic: the player keeps its default.
        frames = [x for key in ("frame_id", "odom_frame_id") if params.get(key)
                  for x in ("-p", f"{key}:={params[key]}")]
        # stdin: the player polls it for a pause key.
        player = subprocess.Popen(
            [f"{ROS}/rtabmap_util/data_player", "--ros-args", "-p", f"database:={args.database}",
             "-p", f"rate:={args.rate}", *frames], stdin=subprocess.DEVNULL,
            stdout=(out / "player.log").open("w"), stderr=subprocess.STDOUT)
        children.insert(0, player)
        idle_since, seen = time.time(), 0
        # A recording pauses where the robot stood still, so 30 s without Info ends the replay only
        # once the player has exited; until then RTAB-Map can still be working through its last frames.
        while (player.poll() is None or time.time() - idle_since < 30) and rtabmap.poll() is None:
            rclpy.spin_once(node, timeout_sec=1.0)
            proc = _proc(rtabmap.pid)
            if proc:
                size = db.stat().st_size if db.exists() else 0
                samples.append((time.time(), *proc, size, grid["cells"]))
            if len(infos) > seen:
                seen, idle_since = len(infos), time.time()
        if rtabmap.poll() is not None:
            raise SystemExit(f"RTAB-Map exited during the replay after {len(infos)} iterations; "
                             f"see {out / 'rtabmap.log'}")
        if player.poll():
            raise SystemExit(f"the player exited with status {player.returncode} after "
                             f"{len(infos)} iterations; see {out / 'player.log'}")
    finally:
        for child in children:
            child.send_signal(signal.SIGINT)
        for child in children:
            try:
                child.wait(timeout=300)  # rtabmap flushes the database on exit
            except subprocess.TimeoutExpired:
                child.kill()
                print(f"killed {child.args[0]} after 300 s; {db} may be incomplete", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()

    if not infos or not samples:
        raise SystemExit(f"RTAB-Map processed no frames; see {out / 'rtabmap.log'} and {out / 'player.log'}")
    rows = replay_rows(infos, samples)
    first, last = nearest(samples, (infos[0][0], infos[-1][0]))
    write_outputs(out, rows, cpu_ms_per_iteration(first[2], last[2], len(infos) - 1))
    print(f"processed {len(rows)} iterations; peak RSS {max(s[1] for s in samples) // 1024} MiB; "
          f"{max(s[3] for s in samples)} threads")


PROGRESS = re.compile(r"Processed (\d+)/\d+")


def offline_rows(statistics: list[tuple[int, bytes]], samples: list[tuple]) -> list[dict]:
    """One row per reprocessed iteration, from RTAB-Map's statistics saved in the output database.

    `samples` are (iterations processed, RSS kB, CPU ticks, threads, database bytes), taken while it ran.
    """
    import zlib

    rows = []
    for (node_id, blob), s in zip(statistics, nearest(samples, range(1, len(statistics) + 1))):
        items = zlib.decompress(blob).decode().strip(";\x00").split(";")
        stats = {key: float(value) for key, _, value in (item.partition(":") for item in items)}
        rows.append(iteration_row(node_id, stats, {"rss_mib": s[1] // 1024, "db_mib": s[4] // (1 << 20)}))
    return rows


def run_offline(args, out: Path, params: dict) -> None:
    """Reprocess every saved frame with rtabmap-reprocess: nothing is skipped however slow an iteration is."""
    import sqlite3

    db, log = out / "rtabmap.db", out / "reprocess.log"
    overrides = [x for k, v in params.items() if "/" in k for x in (f"--{k}", v)]
    # Line-buffered, so the progress read below is the iteration the sample belongs to.
    child = subprocess.Popen(["stdbuf", "-oL", "rtabmap-reprocess", *overrides, args.database, str(db)],
                             stdout=log.open("w"), stderr=subprocess.STDOUT)
    samples = []
    while child.poll() is None:
        time.sleep(1)
        proc = _proc(child.pid)
        with log.open("rb") as f:
            f.seek(max(0, log.stat().st_size - 65536))
            done = PROGRESS.findall(f.read().decode(errors="replace"))
        if proc and done:
            samples.append((int(done[-1]), *proc, db.stat().st_size if db.exists() else 0))
    if child.returncode or not samples:
        raise SystemExit(f"rtabmap-reprocess failed (exit {child.returncode}); see {log}")
    con = sqlite3.connect(f"{db.resolve().as_uri()}?mode=ro", uri=True)
    statistics = con.execute("SELECT id, data FROM Statistics WHERE data IS NOT NULL ORDER BY id").fetchall()
    con.close()
    if not statistics:
        raise SystemExit(f"no iteration statistics in {db}")
    write_outputs(out, offline_rows(statistics, samples),
                  cpu_ms_per_iteration(samples[0][2], samples[-1][2], samples[-1][0] - samples[0][0]),
                  "\nOffline: conversion, grid_update, publish and grid_cells are not measured.\n")
    print(f"processed {len(statistics)} iterations; peak RSS {max(s[1] for s in samples) // 1024} MiB")


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("database", help="saved rtabmap.db whose frames are replayed")
    parser.add_argument("out_dir", help="new directory for the run's outputs")
    parser.add_argument("--params-file", help="RTAB-Map parameters, e.g. a `ros2 param dump /rtabmap` "
                                              "of the deployment being profiled")
    parser.add_argument("-p", "--param", action="append", default=[], metavar="KEY=VALUE",
                        help="parameter override, e.g. -p Rtabmap/MemoryThr=150 (repeatable)")
    parser.add_argument("--rate", type=float, default=0.4,
                        help="playback speed factor; lower it if frames are skipped (default 0.4)")
    parser.add_argument("--offline", action="store_true",
                        help="reprocess every recorded frame without real-time playback "
                             "(no ROS-side timings or published grid size)")
    args = parser.parse_args(argv)
    params = _merged_params(args.params_file, args.param)
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=False)
    (out / "parameters.yaml").write_text(_quoted_params(params))
    (run_offline if args.offline else run)(args, out, params)


if __name__ == "__main__":
    sys.exit(main())
