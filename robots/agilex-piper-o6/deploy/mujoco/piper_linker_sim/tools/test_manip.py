"""HTTP-free pick/place replay test: drive the physics loop directly and print state-machine progress."""
import sys
import time

import numpy as np
import mujoco

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

sys.path.insert(0, str(SIM))
from manipulation import Manipulator  # noqa: E402
from model_assets import model_root  # noqa: E402


m = mujoco.MjModel.from_xml_path(str(model_root() / "scene.xml"))
d = mujoco.MjData(m)
mj = Manipulator(m, d, None)

mujoco.mj_resetData(m, d)
d.qpos[:6] = m.key("home").qpos[:6]
d.ctrl[:] = m.key("home").ctrl[:]
mj.reset_task_state()
mujoco.mj_forward(m, d)

print("Table:", mj.describe_table())

script = sys.argv[1:] or ["pick:红色方块", "place:右侧"]  # i18n-ok: Chinese aliases are runtime object/place names (OBJECTS/PLACES in manipulation.py)
SPEED = float(__import__("os").environ.get("TEST_SPEED", "10"))

walls = time.time()
for cmd in script:
    op, _, arg = cmd.partition(":")
    if op == "pick":
        ok, rid, msg = mj.start_pick(arg)
    elif op == "place":
        ok, rid, msg = mj.start_place(arg)
    elif op == "pp":
        t, _, loc = arg.partition(",")
        ok, rid, msg = mj.start_pick_and_place(t, loc)
    else:
        continue
    print(f">> {cmd}: accepted={ok} run_id={rid} {msg}")
    if not ok:
        continue
    last = None
    while True:
        n = max(1, int(SPEED * m.opt.timestep * 500))
        for _ in range(n):
            mujoco.mj_step(m, d)
        mj.update(n, m.opt.timestep)
        st = mj.task_status(rid)
        if st["state"] != "RUNNING":
            print(f"   [{st['state']}] {st['detail']}   (sim t={d.time:.1f}s)")
            break
        key = st["detail"]
        if key != last:
            last = key
        if d.time > 600:
            print("   timeout")
            break
    for o in mj.scene_objects():
        print(f"   {o['label']:8s} pos={o['position']} grasped={o['grasped']}")
print(f"wall {time.time()-walls:.1f}s  sim t={d.time:.1f}s")
