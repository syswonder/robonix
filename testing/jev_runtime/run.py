# SPDX-License-Identifier: MulanPSL-2.0
"""Run isolated, observation-only MuJoCo episodes."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

import httpx

from monitor import judge, observe
from score import report

ROOT = Path(__file__).resolve().parent
CASES = ("normal", "wrong", "drop", "occluded", "stall")


def stream(case, output, paced):
    args = ["docker", "run", "--rm", "--network", "none", "--user", f"{os.getuid()}:{os.getgid()}",
            "-e", "MUJOCO_GL=egl", "-v", f"{ROOT}/simulate.py:/simulate.py:ro",
            "-v", f"{output}:/data", "--entrypoint", "python3", "mujoco-robonix-bridge:humble",
            "/simulate.py", case, "/data/frames"]
    if paced:
        args.append("--paced")
    with subprocess.Popen(args, stdout=subprocess.PIPE, text=True) as process:
        for line in process.stdout:
            t = int(line)
            yield t, (output / "frames" / f"{t:02}.jpg").read_bytes()
        if process.wait():
            raise RuntimeError("Simulation failed")


def run(case, root, live):
    dest = root / case
    dest.mkdir()
    samples = stream(case, dest, live)
    with (dest / "events.jsonl").open("w") as log:
        if live:
            url = os.environ["JEV_URL"].rstrip("/").removesuffix("/decisions") + "/"
            if not url.startswith("https://"):
                raise ValueError("Use an HTTPS Jev endpoint")
            auth = {"Authorization": "Bearer " + os.environ["JEV_API_KEY"]}
            model = os.environ["JEV_MODEL"]
            with httpx.Client(base_url=url, headers=auth, timeout=12) as client:
                observe(samples, lambda frames: judge(client, model, frames), log)
        else:
            observe(samples, lambda frames: "normal", log)
        # Exhaust the stream to verify the simulator's exit code.
        if next(samples, None) is not None:
            raise RuntimeError("Extra frames")
    print(case, (dest / "events.jsonl").read_text(), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="Send simulated images to Jev")
    parser.add_argument("--case", choices=CASES)
    args = parser.parse_args()
    reports = ROOT / "report"
    reports.mkdir(exist_ok=True)
    root = Path(tempfile.mkdtemp(dir=reports, prefix="live-" if args.live else "offline-"))
    print(root, flush=True)
    if args.live:
        for key in ("JEV_URL", "JEV_MODEL", "JEV_API_KEY"):
            if not os.environ.get(key):
                parser.error(f"Missing {key}")
    for case in [args.case] if args.case else CASES:
        run(case, root, args.live)
    summary = report(root) if args.live else "# Offline pipeline check (constant normal stub)\n\n" + report(root)
    (root / "summary.md").write_text(summary)
    print(summary)
