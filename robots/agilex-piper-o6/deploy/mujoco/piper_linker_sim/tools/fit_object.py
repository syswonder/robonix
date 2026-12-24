"""How large an object can this hand actually hold in a flat grasp pose? - Pure geometric sweep.

Method: take the hand mesh vertex cloud in a **free fist** (with body labels), virtually place a candidate object at (B, 0, A) in the hand base frame, and compute per vertex "how deep the fingers would sink into the object if unobstructed".
   - Interference = the fingers are blocked by the object -> generates grip force (1-4 mm interference is ideal)
   - Both the thumb and the four fingers must engage -> that is a pinch; only the four fingers engaging = pushing the object away
   - The palm must not engage -> otherwise it is "pressing on the object", not grasping

    ../.venv/bin/python tools/fit_object.py
"""
from __future__ import annotations

import itertools
import sys

import numpy as np
import mujoco

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

sys.path.insert(0, str(SIM))
sys.path.insert(0, str(SIM / 'tools'))
import manipulation as M  # noqa: E402
from fit_grasp import hand_cloud_local  # noqa: E402
from model_assets import model_root  # noqa: E402


SCENE = str(model_root() / 'scene.xml')
KP, FR = 20.0, 10.0
CLOSE = [1.30, 0.58, 1.60, 1.60, 1.60, 1.60]


def fist_cloud():
    m = mujoco.MjModel.from_xml_path(SCENE)
    m.actuator_gainprm[6:12, 0] = KP
    m.actuator_biasprm[6:12, 1] = -KP
    m.actuator_forcerange[6:12] = [-FR, FR]
    d = mujoco.MjData(m)
    man = M.Manipulator(m, d, None)
    mujoco.mj_resetData(m, d)
    d.qpos[:6] = m.key('home').qpos[:6]
    d.ctrl[:6] = m.key('home').qpos[:6]
    d.ctrl[6:12] = np.array(CLOSE)
    for _ in range(3000):
        mujoco.mj_step(m, d)
    return hand_cloud_local(m, d)


def depth_mm(P, center, half, gtype):
    loc = P - center
    if gtype == 'box':
        return np.min(half - np.abs(loc), axis=1) * 1000
    r = np.hypot(loc[:, 0], loc[:, 1])
    return np.minimum(half[0] - r, half[1] - np.abs(loc[:, 2])) * 1000


def evaluate(P, names, half_xy, half_z, hxy, hz, gtype='box'):
    """Object half extents (hxy, hz) placed at (B, 0, A); return the cell with the best grasp feel."""
    best = None
    for a in np.arange(0.050, 0.1351, 0.005):
        for b in np.arange(0.030, 0.1051, 0.005):
            half = np.array([hz, hxy, hxy]) if gtype == 'box' else np.array([hz, hxy, hxy])
            dep = depth_mm(P, np.array([b, 0.0, a]), half, gtype)
            per = {}
            for nm in set(names):
                per[nm] = float(dep[names == nm].max())
            fingers = [v for k, v in per.items() if k.startswith('rh_') and 'thumb' not in k
                       and 'hand_base' not in k]
            thumb = max([v for k, v in per.items() if 'thumb' in k] or [-9])
            palm = per.get('rh_hand_base_link', -9)
            n_fing = sum(1 for v in fingers if 0.5 <= v <= 6.0)
            score = dict(a=a, b=b, thumb=thumb, palm=palm, n_fing=n_fing,
                         fing_max=max(fingers) if fingers else -9, fingers=fingers, per=per)
            # Good grasp: thumb and at least 2 fingers engage 0.5-4 mm, palm does not engage
            ok = (0.5 <= thumb <= 6.0 and n_fing >= 2 and palm < 0.3
                  and all(v < 6.0 for v in fingers))
            if ok and (best is None or abs(thumb - 2.0) + abs(max(fingers) - 2.0)
                       < best['cost']):
                score['cost'] = abs(thumb - 2.0) + abs(max(fingers) - 2.0)
                best = score
    return best


def main() -> int:
    P, names = fist_cloud()
    print('Fist vertex cloud: %d points' % len(P))
    print('%-18s %-6s %-6s %8s %8s %6s  %s' %
          ('object (sect x h)', 'A', 'B', 'fing mm', 'thumb mm', 'palm mm', 'per-phalanx interference'))
    cands = [('box', 0.015, 0.030, '3x3x6'), ('box', 0.015, 0.045, '3x3x9'),
             ('box', 0.020, 0.030, '4x4x6'), ('box', 0.020, 0.045, '4x4x9'),
             ('box', 0.025, 0.025, '5x5x5'), ('box', 0.025, 0.035, '5x5x7'),
             ('box', 0.030, 0.030, '6x6x6'), ('box', 0.030, 0.045, '6x6x9'),
             ('box', 0.035, 0.035, '7x7x7'), ('box', 0.040, 0.040, '8x8x8'),
             ('cyl', 0.015, 0.030, 'd3x6'), ('cyl', 0.020, 0.030, 'd4x6'),
             ('cyl', 0.025, 0.025, 'd5x5'), ('cyl', 0.030, 0.030, 'd6x6'),
             ('cyl', 0.030, 0.040, 'd6x8'), ('cyl', 0.035, 0.035, 'd7x7'),
             ('cyl', 0.040, 0.040, 'd8x8')]
    for gt, hxy, hz, label in cands:
        r = evaluate(P, names, hxy, hz, hxy, hz, gt)
        if r is None:
            print('%-18s  --      no position where "thumb + four fingers both engage"' % label)
            continue
        print('%-18s %-6.3f %-6.3f %8.2f %8.2f %6.2f  %s' %
              (label, r['a'], r['b'], max(r['fingers']), r['thumb'], r['palm'],
               {k.replace('rh_', ''): round(v, 1) for k, v in r['per'].items()
                if v > 0.3 and 'hand_base' not in k}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
