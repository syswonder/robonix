"""Reachability sweep: which positions on the table can reach the flat grasp pose (IK residual small enough).

Run this after changing the scene layout (where objects or place zones are placed) to confirm the new positions are inside the hand's workspace.

    ../.venv/bin/python tools/ik_reachability.py
"""
import sys

import numpy as np
import mujoco

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

sys.path.insert(0, str(SIM))
import manipulation as M  # noqa: E402
from model_assets import model_root  # noqa: E402


m = mujoco.MjModel.from_xml_path(str(model_root() / 'scene.xml'))
d = mujoco.MjData(m)
mj = M.Manipulator(m, d, None)
mujoco.mj_resetData(m, d)
d.qpos[:6] = m.key('home').qpos[:6]
mujoco.mj_forward(m, d)

ys = np.arange(-0.32, 0.13, 0.04)
print('IK position error (mm) of the flat grasp pose for an object at (x, y); "--" = no solution (>8 mm)')
print('  x\\y ' + ''.join('%7.2f' % y for y in ys))
for x in (0.44, 0.48, 0.52, 0.56, 0.60, 0.64):
    row = []
    for y in ys:
        p = np.array([x, y, 0.045])
        tp, tq = mj.kin.hand_for_object(p)
        q, pe, re = mj.kin.solve(tp, tq)
        row.append('%7s' % ('%.1f' % (pe * 1000) if pe < 0.008 else '--'))
    print('%5.2f ' % x + ''.join(row))

print('\nPlace poses for the place zones (row at x=0.40):')
for name, p in mj.place_pos.items():
    tp, tq = mj.kin.hand_for_object(p + np.array([0, 0, 0.06]))
    q, pe, re = mj.kin.solve(tp, tq)
    print('  %-7s y=%+.2f  IK position error %.1fmm  orientation %.3frad' % (name, p[1], pe * 1000, re))
