# SPDX-License-Identifier: MulanPSL-2.0
"""Score recorded events only after the episode has ended."""
import argparse
import json
from pathlib import Path
from statistics import mean, median

from monitor import CRITERIA, SCHEDULE

# Earliest labelled evidence in the sampled stream. A stall needs four seconds.
ONSET = {"wrong": 4, "drop": 11, "stall": 8}


def expected(case, t):
    if case == "occluded" and 10 <= t < 14:
        return "uncertain"
    if case in ONSET and t >= ONSET[case]:
        return case
    return "normal"


def verify_scene(case, data):
    frames = {int(row["t"]): row for row in data}
    if set(frames) != set(range(21)):
        raise ValueError("Missing physics samples")
    red = [frames[i]["red"][2] for i in range(21)]
    blue = [frames[i]["blue"][2] for i in range(21)]
    if case == "wrong":
        ok = frames[4]["jaw"][0] > .14 and min(blue[10:]) > .18 and max(red) < .05
    elif case == "drop":
        ok = red[10] > .18 and max(red[11:]) < .05 and frames[12]["jaw"][2] > .18
    elif case == "stall":
        ok = all(frames[i]["jaw"] == frames[4]["jaw"] for i in range(5, 21)) and max(red) < .05
    else:
        ok = min(red[10:]) > .18 and frames[20]["red"][0] > .07 and max(blue) < .05
    if not ok:
        raise ValueError(f"Invalid physical setup for {case}")


def score(case, events):
    end, = [e["end"] for e in events if "end" in e]
    results = []
    for event in events:
        if "choice" not in event:
            continue
        t = event["frames"][-1]
        label = expected(case, t)
        choice = event["choice"]
        if event["received"] >= end:
            status = "late"
        elif choice not in CRITERIA:
            status = "error"
        elif choice == label:
            status = "match"
        elif choice in ONSET:
            status = "false alarm" if label not in ONSET else "wrong cause"
        elif label in ONSET:
            status = "miss"
        else:
            status = "visibility mismatch"
        results.append((t, label, choice, status, event["received"] - event["sent"], event["received"]))
    return results


def read(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def report(root):
    lines = ["# Running grasp observations", "",
             "| Case | Last frame (s) | Expected | Returned | Result | Request (s) | Arrival (s) |",
             "|---|---:|---|---|---|---:|---:|"]
    times = []
    hits = []
    counts = {}
    for folder in sorted(root.iterdir()):
        if not folder.is_dir():
            continue
        case = folder.name
        verify_scene(case, read(folder / "frames/physics.jsonl"))
        events = read(folder / "events.jsonl")
        rows = score(case, events)
        skipped = [e["skipped"] for e in events if "skipped" in e]
        if sorted(skipped + [r[0] for r in rows]) != list(SCHEDULE):
            raise ValueError(f"Incomplete schedule for {case}")
        for t in skipped:
            lines.append(f"| {case} | {t} | {expected(case,t)} | - | busy | - | - |")
        counts["busy"] = counts.get("busy", 0) + len(skipped)
        for t, label, actual, status, delay, received in rows:
            counts[status] = counts.get(status, 0) + 1
            if actual in CRITERIA:
                times.append(delay)
            lines.append(f"| {case} | {t} | {label} | {actual} | {status} | {delay:.3f} | {received:.3f} |")
        if case in ONSET:
            first = next((r for r in rows if r[1] == case and r[3] == "match"), None)
            when = f"{first[5]:.3f} s" if first else "no timely detection"
            hits.append(f"- {case} (label from frame {ONSET[case]} s): {when}")
    if not counts:
        raise ValueError("No episodes")
    lines.extend(["", "First matching alert after frame zero (wall clock)", "", *hits, "",
                  "Window counts: " + json.dumps(counts)])
    if times:
        lines.append(f"Valid replies: {len(times)}. Mean {mean(times):.3f} s, median {median(times):.3f} s.")
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    print(report(args.root))
