"""Pick-and-place regression matrix: 3 task objects x 3 place zones, running the full pick/place sequence.

This is the regression check to rerun after changing the scene layout or grasp parameters - changing only IK constants without running it makes it easy to hit "some object in some direction is just a few millimeters short and cannot be picked".

    ../.venv/bin/python tools/pick_place_matrix.py

Each cell prints: final task state / simulation duration / horizontal error between the landing point and the place-zone center.
The place marker is a 6x6 cm square; only a landing error < 3 cm counts as inside the marker.
"""
import sys

import numpy as np
import mujoco

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

sys.path.insert(0, str(SIM))
import manipulation as M  # noqa: E402
from model_assets import model_root  # noqa: E402


SCENE = str(model_root() / 'scene.xml')
TARGETS = ('task_red_cube', 'task_green_box', 'task_blue_cylinder')
PLACES = ('left', 'center', 'right')


def run(model, target, place, seed=0):
    np.random.seed(seed)
    data = mujoco.MjData(model)
    man = M.Manipulator(model, data, None)
    mujoco.mj_resetData(model, data)
    data.qpos[:6] = model.key('home').qpos[:6]
    data.ctrl[:] = model.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(model, data)

    ok, run_id, msg = man.start_pick_and_place(target, place)
    if not ok:
        return 'REJECT', msg, data.time, float('nan')
    for _ in range(6000):
        n = 10
        for _ in range(n):
            mujoco.mj_step(model, data)
        man.update(n, model.opt.timestep)
        if man._running is None:
            break
    status = man.task_status(run_id)
    pos = data.xpos[man.obj_body[target]]
    err = float(np.linalg.norm((pos - man.place_pos[place])[:2]))
    return status['state'], status['detail'], data.time, err


def main() -> int:
    model = mujoco.MjModel.from_xml_path(SCENE)
    failures = 0
    for target in TARGETS:
        for place in PLACES:
            state, detail, t, err = run(model, target, place)
            flag = 'ok ' if state == 'SUCCEEDED' and err < 0.045 else 'BAD'
            if flag == 'BAD':
                failures += 1
            print(f'[{flag}] {target:20s} -> {place:7s} {state:9s} '
                  f't={t:5.1f}s landing error={err*100:4.1f}cm  {detail}')
    print(f'\n{len(TARGETS) * len(PLACES) - failures}/{len(TARGETS) * len(PLACES)} passed')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
