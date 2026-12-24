"""Locate the grasp point: where the object should sit in the palm cavity - use the hand mesh cloud in a **free fist** to compute interference.

The criterion is neither "no clipping is enough" nor "just touching": just touching means zero grip force, so the object cannot be lifted.
What we want is "if unobstructed, the fingers would sink d millimeters into the object surface" - this d (interference depth) is where the servo-generated grip force comes from.
Use d = 2-4 mm: enough force (about 3-6 N at kp=20) without flinging the object away.

    ../.venv/bin/python tools/fit_grasp.py
"""
from __future__ import annotations

import sys

import numpy as np
import mujoco

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

sys.path.insert(0, str(SIM))
import manipulation as M  # noqa: E402
from model_assets import model_root  # noqa: E402


SCENE = str(model_root() / 'scene.xml')
KP, FR = 20.0, 10.0
# Real robot close_fist() = the official O6 fist pose (same set as the "Fist" preset on the server.py page)
CLOSE = [float(v) for v in sys.argv[1:7]] or [1.30, 0.58, 1.60, 1.60, 1.60, 1.60]
DETAIL_A = float(sys.argv[7]) if len(sys.argv) > 7 else 0.100
DETAIL_B = float(sys.argv[8]) if len(sys.argv) > 8 else 0.085


def hand_cloud_local(m, d):
    """All hand mesh vertices in the fist pose (hand base frame) plus the body name of each point."""
    ids = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, M.HAND_BODY)}
    changed = True
    while changed:
        changed = False
        for b in range(m.nbody):
            if b not in ids and m.body_parentid[b] in ids:
                ids.add(b)
                changed = True
    hb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, M.HAND_BODY)
    pts, names = [], []
    for g in range(m.ngeom):
        gid = m.geom_dataid[g]
        if m.geom_bodyid[g] not in ids or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or gid < 0:
            continue
        v = m.mesh_vert[m.mesh_vertadr[gid]:m.mesh_vertadr[gid] + m.mesh_vertnum[gid]]
        pts.append(v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
        names += [m.body(m.geom_bodyid[g]).name] * len(v)
    P = np.vstack(pts)
    R = d.xmat[hb].reshape(3, 3)
    return (P - d.xpos[hb]) @ R, np.array(names)


def depth_mm(P, center, half, gtype):
    """Depth of each vertex inside the object (mm); negative = how far outside. Pure "if unobstructed" geometry."""
    loc = P - center
    if gtype == mujoco.mjtGeom.mjGEOM_BOX:
        return np.min(half - np.abs(loc), axis=1) * 1000
    r = np.hypot(loc[:, 0], loc[:, 1])
    return np.minimum(half[0] - r, half[1] - np.abs(loc[:, 2])) * 1000


def posed_cloud(m, d, hand_ctrl):
    """Open the fingers to the given angles; return (vertex cloud in hand base frame, array of body names)."""
    mujoco.mj_resetData(m, d)
    d.qpos[:6] = m.key('home').qpos[:6]
    d.ctrl[:6] = m.key('home').qpos[:6]
    d.ctrl[6:12] = np.array(hand_ctrl)
    for _ in range(3000):
        mujoco.mj_step(m, d)
    return hand_cloud_local(m, d)


def thumb_scan() -> int:
    """Sweep the two thumb joints: which angles bring the thumb to the near side of the object (pinching against the four fingers)."""
    m = mujoco.MjModel.from_xml_path(SCENE)
    m.actuator_gainprm[6:12, 0] = KP
    m.actuator_biasprm[6:12, 1] = -KP
    m.actuator_forcerange[6:12] = [-FR, FR]
    d = mujoco.MjData(m)
    man = M.Manipulator(m, d, None)
    gid = man.obj_geom['task_red_cube']
    size = m.geom_size[gid].copy()
    half = np.array([size[2], size[0], size[1]])
    fingers = M.HAND_CLOSED[2:]
    A, B = 0.100, 0.090
    print('Four fingers closed %s, object in hand frame (%0.3f, 0, %0.3f), half extents %s'
          % (fingers, B, A, np.round(half, 4)))
    print('%-8s' % 'yaw\\pitch' + ''.join('%14s' % ('%.2f' % p) for p in np.arange(0.0, 0.581, 0.1)))
    for yaw in np.arange(0.0, 1.361, 0.2):
        row = []
        for pitch in np.arange(0.0, 0.581, 0.1):
            P, names = posed_cloud(m, d, [yaw, pitch] + list(fingers))
            dep = depth_mm(P, np.array([B, 0.0, A]), half, m.geom_type[gid])
            tm = names == 'rh_thumb_distal'
            deepest, closest = dep[tm].max(), dep[tm].max()
            # Whether the thumb tip is on the near or far side of the object (object y half-width is only 15 mm)
            tip_y = P[tm][np.argmax(dep[tm])][1]
            row.append('%6.1f/%+5.1f' % (deepest, tip_y * 1000))
        print('%-8.2f' % yaw + ''.join('%14s' % c for c in row))
    print('\nEach cell = deepest thumb distal interference mm / hand-frame y of that point mm (object sides at y=+/-15 mm)')
    return 0


def main() -> int:
    if '--thumb' in sys.argv:
        return thumb_scan()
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
    P, names = hand_cloud_local(m, d)
    is_thumb = np.array([n.startswith('rh_thumb') for n in names])
    print('Fist hand vertex cloud: %d points, closure %s' % (len(P), CLOSE))

    axes = np.arange(0.085, 0.1301, 0.005)
    for name, meta in M.OBJECTS.items():
        if name != 'task_red_cube':
            continue                      # all three objects share the same cross-section/height, one is enough
        gid = man.obj_geom[name]
        gtype = m.geom_type[gid]
        size = m.geom_size[gid].copy()
        half = (np.array([size[2], size[0], size[1]]) if gtype == mujoco.mjtGeom.mjGEOM_BOX
                else np.array([size[1], size[0], size[0]]))
        print('\n%s  half extents in hand base frame (vertical, horizontal, horizontal)=%s' % (name, np.round(half, 4)))
        print('  Each cell = deepest four-finger interference / deepest thumb interference (mm), "--"=out of reach')
        print('  B\\A  ' + ''.join('%13s' % ('%.3f' % a) for a in axes))
        for b in np.arange(0.070, 0.1051, 0.005):
            row = []
            for a in axes:
                dep = depth_mm(P, np.array([b, 0.0, a]), half, gtype)
                f, t = dep[~is_thumb].max(), dep[is_thumb].max()
                row.append('%13s' % ('--' if f < 0 else '%.1f/%.1f' % (f, t)))
            print('  %.3f' % b + ''.join(row))
        print('\n  Per-phalanx breakdown (A=%.3f, B=%.3f):' % (DETAIL_A, DETAIL_B))
        dep = depth_mm(P, np.array([DETAIL_B, 0.0, DETAIL_A]), half, gtype)
        for nm in sorted(set(names)):
            print('     %-28s deepest %+7.2fmm' % (nm, dep[names == nm].max()))
    print('\nTable values = how many mm the fingers would sink into the object if unobstructed ("--" = cannot reach at all).')
    print('Target 2-4 mm; A is how far the object center is from the hand base along the fingertip direction, B is how much higher the hand base is than the object center.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
