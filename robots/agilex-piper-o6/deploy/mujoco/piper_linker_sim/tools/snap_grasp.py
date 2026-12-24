"""Pose the arm at the "nominal grasp pose + closed fingers" state and take snapshots for eyeballing the grasp geometry.

    ../.venv/bin/python tools/snap_grasp.py <object name> [A] [B] [UP]

If A/B/UP are not given, the constants in manipulation.py are used. The object is frozen while the fingers close (simulating "resting on the table, blocked by the fingers"), so what is shown is pure geometry without dynamics interference.
"""
from __future__ import annotations

import os
import sys

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

os.environ.setdefault('MUJOCO_GL', 'egl')

import numpy as np
import mujoco

sys.path.insert(0, str(SIM))
import manipulation as M  # noqa: E402
from model_assets import model_root  # noqa: E402


SCENE = str(model_root() / 'scene.xml')


def main() -> int:
    obj = sys.argv[1] if len(sys.argv) > 1 else 'task_red_cube'
    a = float(sys.argv[2]) if len(sys.argv) > 2 else M.A_FINGER
    b = float(sys.argv[3]) if len(sys.argv) > 3 else M.B_PALM
    up = float(sys.argv[4]) if len(sys.argv) > 4 else M.GRASP_UP

    m = mujoco.MjModel.from_xml_path(SCENE)
    d = mujoco.MjData(m)
    man = M.Manipulator(m, d, None)
    mujoco.mj_resetData(m, d)
    d.qpos[:6] = m.key('home').qpos[:6]
    d.ctrl[:] = m.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(m, d)

    j = man.obj_jnt[obj]
    adr, dof = m.jnt_qposadr[j], m.jnt_dofadr[j]
    frozen = d.qpos[adr:adr + 7].copy()

    p_obj = d.xpos[man.obj_body[obj]].copy()
    quat, ez, ex = man.kin.grasp_frame(man.kin.heading_for(p_obj))
    tp_des = p_obj + np.array([0, 0, up]) - a * ez - b * ex

    d.ctrl[6:12] = M.HAND_OPEN
    tp_cmd = tp_des.copy()
    for it in range(10):
        q, pe, re = man.kin.solve(tp_cmd, quat)
        d.ctrl[:6] = q
        for _ in range(1200):
            d.qpos[adr:adr + 7] = frozen
            d.qvel[dof:dof + 6] = 0.0
            mujoco.mj_step(m, d)
        err = tp_des - d.xpos[man.kin.hand]
        if np.linalg.norm(err) < 0.0008:
            break
        tp_cmd = tp_cmd + err
    print('%s: pose error %.2fmm (IK residual %.2fmm)  A=%.3f B=%.3f UP=%.3f'
          % (obj, np.linalg.norm(err) * 1000, pe * 1000, a, b, up))

    d.ctrl[6:12] = np.array(M.HAND_CLOSED)
    for _ in range(2500):
        d.qpos[adr:adr + 7] = frozen
        d.qvel[dof:dof + 6] = 0.0
        mujoco.mj_step(m, d)
    print('Contacts after finger closure: %d' % man.object_hand_contacts(obj))

    out = '/tmp/grasp_%s.png' % obj
    np.save(out + '.qpos.npy', d.qpos.copy())
    r = mujoco.Renderer(m, 720, 1280)
    cam = mujoco.MjvCamera()
    import PIL.Image
    for name, az, el, dist in (('top', 40.0, -89.0, 0.40), ('front', 150.0, -25.0, 0.28),
                               ('side', 60.0, -20.0, 0.26), ('iso', 130.0, -35.0, 0.24)):
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [p_obj[0], p_obj[1], p_obj[2] + 0.03]
        cam.azimuth, cam.elevation, cam.distance = az, el, dist
        r.update_scene(d, cam)
        PIL.Image.fromarray(r.render()).save(out.replace('.png', '_%s.png' % name))
    print(out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
