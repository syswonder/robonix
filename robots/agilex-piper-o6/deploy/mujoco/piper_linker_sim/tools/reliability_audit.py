"""Simulation reliability audit: run the full pick-and-place matrix and quantify three classes of problems frame by frame.

  A. Clipping - how deep hand mesh vertices sink into the object / how deep the arm sinks into the table
  B. Chatter  - jumps in actuator commands and abrupt changes in joint velocity between adjacent control cycles
  C. Floating pickup - the **actual gap** from the hand mesh to the object surface when the grasp is established (not an indirect "how far from the theoretical palm-cavity center" criterion, which previously misjudged 14-23 mm gaps as acceptable)

Clipping is judged **geometrically**: how deep hand mesh vertices sink into the object. It cannot be found in the contact list - contact compression on the order of 1 mm is itself normal contact; only a geometric measure can distinguish "finger pad flattened" from "phalanx inserted".

    ../.venv/bin/python tools/reliability_audit.py

A non-zero exit code means some metric exceeded its threshold.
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

# Thresholds
# Clipping only looks at **depth**, not vertex count: the grasp is now produced by real contact force (2.5 N at the fingertip),
# and the fingertip mesh and the object surface naturally have ~1 mm of contact compression (on real hardware it is rubber pad deformation;
# here it is MuJoCo contact stiffness m_eff/timeconst^2). At the same 1 mm depth, a tangential graze brings out
# thousands of vertices while a head-on press brings out only a few hundred - vertex count has no discriminating power under this mechanism and is for reference only.
# Beyond 2 mm it is no longer "finger pad flattened" but a rigid phalanx inserted into the object.
CLIP_DEPTH_MAX_MM = 2.0   # deepest penetration (mm)
ARM_TABLE_PEN_MAX_MM = 3.0   # max arm penetration into the table (mm); MuJoCo contact
                             # itself has 1-2 mm compliance, an occasional graze is not a problem
CTRL_JUMP_MAX = 0.02      # upper bound on |delta ctrl| between adjacent samples (rad); under the rate limit, 10 ms moves at most 0.012
QVEL_JUMP_MAX = 0.50      # single-step |delta qvel| upper bound. Normal acceleration/deceleration is 0.16-0.32; at task end
                          # an occasional 0.47 happens (one acceleration spike, not repeated)
CHATTER_MAX = 4           # chatter count: number of times the joint velocity reverses while the arm should be still. A single acceleration does not count;
                          # real "chatter" is repeated reversal between adjacent samples, and this count would spike.
                          # Count threshold 0.05 rad/s (approx. 3 deg/s): measured, at the instant the fingers close the arm is dragged
                          # into a 0.01-0.03 rad/s residual pause (0.7-1.5 deg/s, position servo +
                          # joint friction stick-slip noise); that is not chatter, and counting it would only drown the real signal
HOLD_VEL_MAX = 0.15       # upper bound on |qvel| while the arm "should be still". Measured noise floor: median 0.016,
                          # 95th percentile 0.028, occasional 0.13 (position servo + joint
                          # frictionloss=0.3 stick-slip micro-motion; joint angle change within 0.5 s
                          # <0.011 rad, approx. 0.6 deg, invisible to the eye). "Sustained chatter" is judged by
                          # CHATTER_MAX; this only catches one-off creep
GRASP_GAP_MAX_MM = 3.0    # max gap from the hand mesh to the object surface when the grasp is established. The fingertips must
                          # actually touch; previously "how far from the palm-cavity center" was used as the criterion, which
                          # accepted 14-23 mm gaps (fingers not touching at all)
CHATTER_VEL = 0.05        # velocity threshold for the chatter count (rad/s), see CHATTER_MAX
GRASP_CONTACT_MIN = 3     # lower bound on the number of hand-object physical contact points when the grasp is established
FLOAT_MM = 3.0            # object floating criterion: not held and more than this far above the table
HOME_TOL_RAD = 0.05       # max deviation of the 6 joints from the home keyframe after reset (rad)


def hand_vertex_cloud(model):
    """Vertices of all hand mesh geoms (downsampled to ~4000), together with geom ids."""
    hand_ids = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, M.HAND_BODY)}
    changed = True
    while changed:
        changed = False
        for b in range(model.nbody):
            if b not in hand_ids and model.body_parentid[b] in hand_ids:
                hand_ids.add(b)
                changed = True
    geoms = []
    total = 0
    for g in range(model.ngeom):
        if model.geom_bodyid[g] not in hand_ids:
            continue
        gid = model.geom_dataid[g]
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or gid < 0:
            continue
        n = model.mesh_vertnum[gid]
        geoms.append((g, model.mesh_vertadr[gid], n))
        total += n
    step = max(1, total // 4000)
    cloud = []
    for g, adr, n in geoms:
        idx = np.arange(adr, adr + n, step)
        cloud.append((g, idx))
    return cloud


def surface_gap_mm(d, model, cloud, obj_geom_id, half_hand_frame):
    """Minimum distance from hand mesh vertices to the object surface (mm); negative = penetration.

    Note that half must be "the object's half extents in the hand base frame": when the object is upright its half-height
    lies on the hand frame's x axis, so the object's own local half extents cannot be used directly.
    """
    pc = d.geom_xpos[obj_geom_id]
    R = d.geom_xmat[obj_geom_id].reshape(3, 3)
    best = 9.0
    for g, idx in cloud:
        v = model.mesh_vert[idx]
        w = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        loc = (w - pc) @ R
        dd = np.abs(loc) - half_hand_frame
        inside = np.all(dd <= 0, axis=1)
        if inside.any():
            return -float((half_hand_frame - np.abs(loc[inside])).min()) * 1000
        best = min(best, float(np.linalg.norm(np.maximum(dd, 0.0), axis=1).min()))
    return best * 1000


def clip_metric(d, model, cloud, obj_geom_id):
    """Hand mesh vertices lying inside the object -> (count, deepest penetration mm).

    Count indicates "area", depth indicates "visible or not": grazing 0.2 mm is imperceptible to the eye,
    poking 5 mm in is obvious clipping.
    """
    gid = obj_geom_id
    half = model.geom_size[gid]
    p_obj = d.geom_xpos[gid]
    R_obj = d.geom_xmat[gid].reshape(3, 3)
    gtype = model.geom_type[gid]
    n = 0
    depth = 0.0
    for g, idx in cloud:
        v = model.mesh_vert[idx]
        w = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        loc = (w - p_obj) @ R_obj
        if gtype == mujoco.mjtGeom.mjGEOM_BOX:
            d_in = half - np.abs(loc)
            inside = np.all(d_in >= 0, axis=1)
            if inside.any():
                n += int(inside.sum())
                depth = max(depth, float(d_in[inside].min(axis=1).max()))
        else:                                   # cylinder: size = (r, half_len, _)
            r = np.hypot(loc[:, 0], loc[:, 1])
            d_in = np.stack([half[0] - r, half[1] - np.abs(loc[:, 2]),
                             np.full(len(loc), 9.9)], axis=1)
            inside = np.all(d_in >= 0, axis=1)
            if inside.any():
                n += int(inside.sum())
                depth = max(depth, float(d_in[inside].min(axis=1).max()))
    return n, depth * 1000


def run_case(model, cloud, target, place, sample_every=5):
    data = mujoco.MjData(model)
    man = M.Manipulator(model, data, None)
    mujoco.mj_resetData(model, data)
    data.qpos[:6] = model.key('home').qpos[:6]
    data.ctrl[:] = model.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(model, data)

    arm_bodies = set()
    for b in range(model.nbody):
        n = model.body(b).name
        if n and (n.startswith('link') or n in ('base_link',) or n.startswith('rh_') or n.startswith('adapter')):
            arm_bodies.add(n)
    obj_g = man.obj_geom[target]
    obj_b = man.obj_body[target]
    # surface_gap_mm transforms vertices into the **object's own** frame, so use the object's local half extents
    half_hf = np.array(model.geom_size[obj_g])
    rest_z = data.xpos[obj_b][2]
    table_z = man.table_z

    ok, rid, msg = man.start_pick_and_place(target, place)
    if not ok:
        return {'state': 'REJECT', 'detail': msg}

    stats = {
        'clip': 0, 'clip_depth': 0.0, 'ctrl_jump': 0.0, 'qvel_jump': 0.0, 'arm_pen': 0.0,
        'grasp_contacts': None, 'grasp_palm': None, 'float': 0,
        'min_obj_z_held': 9.9, 'steps': 0, 'ctrl_t': 0.0, 'qvel_t': 0.0,
        'hold_vel': 0.0, 'hold_t': 0.0, 'chatter': 0, 'last_dv': 0.0,
    }
    prev_ctrl = data.ctrl[:6].copy()
    prev_qvel = data.qvel[:6].copy()
    held_seen = False
    n = 10
    for it in range(9000):
        for _ in range(n):
            mujoco.mj_step(model, data)
        man.update(n, model.opt.timestep)
        stats['steps'] += 1

        # B. Chatter
        dc = float(np.abs(data.ctrl[:6] - prev_ctrl).max())
        dv = float(np.abs(data.qvel[:6] - prev_qvel).max())
        if dc > stats['ctrl_jump']:
            stats['ctrl_jump'], stats['ctrl_t'] = dc, data.time
        if dv > stats['qvel_jump']:
            stats['qvel_jump'], stats['qvel_t'] = dv, data.time
        # Whether it shakes while it should be still: when the step is SetHand (fingers only) or the arm is judged settled,
        # joint velocity should be near 0. Real "chatter" shows up here, not in the motion phases.
        step = man._step
        holding = isinstance(step, M.SetHand) or (
            isinstance(step, M.MoveArm) and step.q is not None
            and man.arm_settled(step.q, 0.05, 0.10))
        if holding:
            k = int(np.argmax(np.abs(data.qvel[:6])))
            v = float(data.qvel[k])
            if abs(v) > stats['hold_vel']:
                stats['hold_vel'], stats['hold_t'] = abs(v), data.time
            # Chatter count: a joint's velocity reversing back and forth while "should be still" = real chatter.
            # (Acceleration -> deceleration in motion phases reverses anyway, so count only inside holding)
            if abs(v) > CHATTER_VEL and abs(stats['last_dv']) > CHATTER_VEL \
                    and v * stats['last_dv'] < 0:
                stats['chatter'] += 1
            stats['last_dv'] = v if abs(v) > CHATTER_VEL else stats['last_dv']
        else:
            stats['last_dv'] = 0.0
        prev_ctrl = data.ctrl[:6].copy()
        prev_qvel = data.qvel[:6].copy()

        # A. Clipping (sample once every sample_every iterations; enough and not too slow)
        if it % sample_every == 0:
            cnt, dep = clip_metric(data, model, cloud, obj_g)
            stats['clip'] = max(stats['clip'], cnt)
            stats['clip_depth'] = max(stats['clip_depth'], dep)
            for j in range(data.ncon):
                c = data.contact[j]
                g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1)
                g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2)
                if (g1 == 'table_top') != (g2 == 'table_top'):
                    other = c.geom2 if g1 == 'table_top' else c.geom1
                    body = model.body(model.geom_bodyid[other]).name
                    if body in arm_bodies:            # an arm body is pressing into the table
                        stats['arm_pen'] = max(stats['arm_pen'], -c.dist * 1000)

        # C. Floating pickup
        held = man.held == target
        if held and not held_seen:
            held_seen = True
            stats['grasp_contacts'] = man.object_hand_contacts(target)
            stats['grasp_palm'] = surface_gap_mm(data, model, cloud, obj_g, half_hf)
        z = float(data.xpos[obj_b][2])
        if held:
            stats['min_obj_z_held'] = min(stats['min_obj_z_held'], z)
        elif held_seen and z > table_z + 0.06:
            stats['float'] += 1        # already released but still in mid-air

        if man._running is None:
            break

    st = man.task_status(rid)
    err_cm = float(np.linalg.norm((data.xpos[obj_b] - man.place_pos[place])[:2])) * 100
    stats.update(state=st['state'], detail=st['detail'][:40], err_cm=round(err_cm, 1),
                 t=round(data.time, 1))
    return stats


def check_reset(model) -> list[str]:
    """Whether reset is clean: objects back at their spawn positions, arm back at home, grasp constraints released."""
    problems = []
    data = mujoco.MjData(model)
    man = M.Manipulator(model, data, None)
    mujoco.mj_resetData(model, data)
    data.qpos[:6] = model.key('home').qpos[:6]
    data.ctrl[:] = model.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(model, data)
    spawn = {n: data.xpos[man.obj_body[n]].copy() for n in M.OBJECTS}

    man.start_pick('task_red_cube')
    held_once = False
    for _ in range(4000):
        for _ in range(10):
            mujoco.mj_step(model, data)
        man.update(10, model.opt.timestep)
        held_once = held_once or man.held is not None
        if man._running is None:
            break
    if not held_once:
        problems.append('no grasp established during the pick phase; reset check is meaningless')
    table = man.table_z
    # Reset
    mujoco.mj_resetData(model, data)
    data.qpos[:6] = model.key('home').qpos[:6]
    data.ctrl[:] = model.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(model, data)
    for _ in range(300):
        mujoco.mj_step(model, data)
    for n, p0 in spawn.items():
        p = data.xpos[man.obj_body[n]]
        if float(np.linalg.norm(p - p0)) > 0.01:
            problems.append(f'{n} deviated from its spawn position after reset by {np.linalg.norm(p-p0)*1000:.0f}mm')
    if man.held is not None:
        problems.append('grasp state still attached after reset')
    # The home keyframe is now all zeros for the six joints (matching the real robot's piper_ctrl_by_sdk.move_to_home),
    # so compare directly against the keyframe instead of hard-coding a pose.
    home_q = model.key('home').qpos[:6]
    drift = np.abs(np.asarray(data.qpos[:6]) - home_q)
    if float(drift.max()) > HOME_TOL_RAD:
        problems.append('arm deviated from home after reset by %.3f rad (joint%d)'
                        % (float(drift.max()), int(drift.argmax()) + 1))
    return problems


def main() -> int:
    model = mujoco.MjModel.from_xml_path(SCENE)
    cloud = hand_vertex_cloud(model)
    reset_problems = check_reset(model)
    print('Reset check: ' + ('OK' if not reset_problems else '; '.join(reset_problems)))
    print(f'Hand mesh sample points: {sum(len(i) for _, i in cloud)}')

    bad = []
    print('\n%-20s %-7s %-9s %6s %8s %9s %9s %6s %7s %6s %8s  %s' % (
        'task', 'state', 'land cm', 'clip mm', 'ctrl jump', 'qvel jump', 'armpen mm',
        'grasp#', 'palm mm', 'float', 'hold qv', 'notes'))
    for target in M.OBJECTS:
        for place in M.PLACES:
            r = run_case(model, cloud, target, place)
            if r['state'] == 'REJECT':
                print('%-20s REJECT %s' % (target, r['detail'])); continue
            flags = []
            if r['clip_depth'] > CLIP_DEPTH_MAX_MM:
                flags.append('clip %.1fmm' % r['clip_depth'])
            if r['ctrl_jump'] > CTRL_JUMP_MAX: flags.append('cmd jump')
            if r['qvel_jump'] > QVEL_JUMP_MAX: flags.append('vel jump')
            if r['chatter'] > CHATTER_MAX: flags.append('chatter %d' % r['chatter'])
            if r['hold_vel'] > HOLD_VEL_MAX: flags.append('hold chatter')
            if r['arm_pen'] > ARM_TABLE_PEN_MAX_MM: flags.append('arm-table clip')
            if r['grasp_palm'] is None or r['grasp_palm'] > GRASP_GAP_MAX_MM:
                flags.append('missed grasp(gap %.1fmm)' % (r['grasp_palm'] or -1))
            if (r['grasp_contacts'] or 0) < GRASP_CONTACT_MIN:
                flags.append('few contacts(%d)' % (r['grasp_contacts'] or 0))
            if r['float']: flags.append('floating')
            if r['state'] != 'SUCCEEDED': flags.append('task failed')
            if flags: bad.append((target, place, flags))
            print('%-20s %-7s %-9s %6.2f %8.3f %9.3f %9.1f %6s %7.1f %6d %8.3f  %s' % (
                target[:20], r['state'][:7], r['err_cm'], r['clip_depth'], r['ctrl_jump'],
                r['qvel_jump'], r['arm_pen'], r['grasp_contacts'],
                r['grasp_palm'] if r['grasp_palm'] is not None else -1,
                r['float'], r['hold_vel'], ' '.join(flags) if flags else 'chatter count %d' % r['chatter']))
            if flags:
                print('    - ctrl jump at t=%.1fs, qvel jump at t=%.1fs' % (r['ctrl_t'], r['qvel_t']))

    print('\nThresholds: clip depth>%.1fmm / ctrl jump>%.3f / qvel jump>%.2f / arm-table penetration>%.0fmm / grasp gap>%.0fmm / hold qvel>%.2f'
          % (CLIP_DEPTH_MAX_MM, CTRL_JUMP_MAX, QVEL_JUMP_MAX, ARM_TABLE_PEN_MAX_MM,
             GRASP_GAP_MAX_MM, HOLD_VEL_MAX))
    print('      Clip criterion: penetration depth>%.1fmm (vertex count for reference only); grasp criterion: fingertip gap<%.1fmm and contacts>=%d'
          % (CLIP_DEPTH_MAX_MM, GRASP_GAP_MAX_MM, GRASP_CONTACT_MIN))
    if bad:
        print('\nProblematic combinations:')
        for t, p, f in bad:
            print('  %s -> %s : %s' % (t, p, ', '.join(f)))
        return 1
    print('\nAll passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
