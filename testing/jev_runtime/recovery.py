# SPDX-License-Identifier: MulanPSL-2.0
"""A bounded, provider-side stop and recovery experiment for simulated picks."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
import io
import json
from pathlib import Path
import tempfile
import threading
import time

import mujoco as mj
from PIL import Image

from monitor import SCHEDULE, live_judge, window
from score import expected
from simulate import CASES, MODEL, drive, ramp

FAULTS = ("wrong", "drop", "stall")


def settle(model, data):
    """Replace the trajectory with a position hold. Require 100 ms of quiet jaws."""
    data.ctrl[:] = data.qpos[-4:]
    quiet = 0
    for _ in range(round(1 / model.opt.timestep)):
        mj.mj_step(model, data)
        quiet = quiet + 1 if max(abs(data.qvel[-4:])) < .001 else 0
        if quiet * model.opt.timestep >= .1:
            return True
    return False


def retreat(model, data):
    """Open, lift and return over the workspace without resetting either block."""
    x, _, z = data.mocap_pos[0]
    gap = (data.ctrl[2] - data.ctrl[0]) / 2
    for step in range(round(4 / model.opt.timestep) + 1):
        t = step * model.opt.timestep
        center = x * (1 - ramp(t, 2, 4))
        height = z + (.24 - z) * ramp(t, 1, 2)
        width = gap + (.078 - gap) * ramp(t, 0, 1)
        data.ctrl[:] = [center-width, height, center+width, height]
        data.mocap_pos[0] = [center, 0, height]
        mj.mj_step(model, data)


class Episode:
    def __init__(self, case, decide, dest):
        self.model = mj.MjModel.from_xml_string(MODEL)
        self.data = mj.MjData(self.model)
        self.case = case
        self.decide = decide
        self.dest = dest
        self.allowed = "start"
        self.lock = threading.Lock()
        self.actions = []
        self.stops = []

    def record(self, **event):
        with (self.dest / "motion.jsonl").open("a") as log:
            print(json.dumps(dict(attempt=len(self.actions), **event)), file=log)
        print(event, flush=True)

    def pick(self, action: str) -> str:
        if not self.lock.acquire(blocking=False):
            raise ValueError("busy")
        try:
            if self.allowed is None or action != self.allowed:
                raise ValueError("unexpected action")
            self.allowed = None
            self.actions.append(action)
            if action == "retarget":
                retreat(self.model, self.data)
            case = self.case if action == "start" else "normal"
            with mj.Renderer(self.model, height=480, width=640) as renderer:
                return self.move(case, renderer)
        finally:
            self.lock.release()

    def halt(self, choice, t):
        confirmed = settle(self.model, self.data)
        self.stops.append(choice)
        self.record(stop=t, reason=choice, confirmed=confirmed,
                    speed=float(max(abs(self.data.qvel[-4:]))))
        if confirmed and choice in FAULTS and len(self.actions) == 1:
            self.allowed = "retarget"
            raise ValueError(f"JEV_STOPPED {choice}")
        raise ValueError(f"NO_RETRY {choice} confirmed={confirmed}")

    def move(self, case, renderer):
        data = self.data
        # Only the corrective controller uses the simulated red position.
        offset = data.body("red").xpos[0] + .15 if len(self.actions) == 2 else 0
        hz = round(1 / self.model.opt.timestep)
        history = {}
        pending = None
        start = time.monotonic()
        with ThreadPoolExecutor(max_workers=1) as pool:
            for step in range(20 * hz + 1):
                t = step / hz
                if step % 10 == 0:
                    if self.decide:
                        time.sleep(max(0, start + t - time.monotonic()))
                    if pending and pending.done():
                        choice = pending.result()
                        pending = None
                        self.record(choice=choice, received=t)
                        if choice != "normal":
                            self.halt(choice, t)
                drive(data, case, t, initialize=len(self.actions) == 1)
                shift = offset * ramp(t, 0, 3)
                data.ctrl[[0, 2]] += shift
                data.mocap_pos[0, 0] += shift
                mj.mj_step(self.model, data)
                if step % (2 * hz) or t > SCHEDULE[-1]:
                    continue
                renderer.update_scene(data, camera="front")
                buf = io.BytesIO()
                Image.fromarray(renderer.render()).save(buf, "JPEG", quality=90)
                history[int(t)] = buf.getvalue()
                (self.dest / f"{len(self.actions)}-{int(t):02}.jpg").write_bytes(history[int(t)])
                if t not in SCHEDULE:
                    continue
                if pending:
                    self.halt("stale", t)
                frames = window(history, int(t))
                self.record(sent=t, frames=[i for i, _ in frames])
                if self.decide:
                    pending = pool.submit(self.decide, frames)
                else:
                    choice = expected(case, t)
                    self.record(choice=choice, received=t)
                    if choice != "normal":
                        self.halt(choice, t)
            if pending:
                self.halt("late", 20)
        red = data.body("red").xpos.tolist()
        self.record(red=red)
        if not (red[0] > .04 and red[2] > .15):
            raise ValueError("physical goal not met")
        return "lifted"


if __name__ == "__main__":
    from harness import exercise

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, default="wrong")
    parser.add_argument("--live", action="store_true")
    args = parser.parse_args()
    reports = Path(__file__).resolve().parent / "report"
    reports.mkdir(exist_ok=True)
    dest = Path(tempfile.mkdtemp(dir=reports, prefix="recovery-"))
    print(dest, flush=True)
    with live_judge(timeout=4) if args.live else nullcontext() as decide:
        episode = Episode(args.case, decide, dest)
        status = exercise(dest, episode.pick)
        actions = ["start", "retarget"] if args.case in FAULTS else ["start"]
        expected_status = "failed" if args.case == "occluded" else "done"
        print(status, episode.actions)
        stops = [] if args.case == "normal" else [expected(args.case, 12)]
        if episode.actions != actions or status != expected_status or episode.stops != stops:
            raise SystemExit("unexpected recovery outcome")
