# SPDX-License-Identifier: MulanPSL-2.0
"""Offline planning for the original D1 lift-then-rotate preparation.
Only SDK kinematics are used; this module never constructs a controller.
"""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp

ORIGINAL_RPY_DEG = [178., 61., -175.]


def solve_local(kin, head, seed, target, limits):
    seed = np.asarray(seed, float)
    lower = np.maximum(limits[2:, 0], seed-np.deg2rad(8))
    upper = np.minimum(limits[2:, 1], seed+np.deg2rad(8))
    def residual(q):
        T = kin.ee_in_base(head, q)
        return np.r_[(T[:3,3]-target[:3,3])/.001,
                     Rotation.from_matrix(target[:3,:3] @ T[:3,:3].T).as_rotvec()/np.deg2rad(1)]
    result = least_squares(residual, np.clip(seed, lower+1e-10, upper-1e-10),
                           bounds=(lower, upper), diff_step=1e-4, max_nfev=200,
                           ftol=1e-10, xtol=1e-10, gtol=1e-10)
    q = result.x
    T = kin.ee_in_base(head,q)
    pe = float(np.linalg.norm(T[:3,3]-target[:3,3]))
    re = float(Rotation.from_matrix(target[:3,:3] @ T[:3,:3].T).magnitude())
    if not np.isfinite(q).all() or pe > .003 or re > np.deg2rad(5):
        raise ValueError(f'Local IK failed: {pe*1000:.3f}mm / {np.rad2deg(re):.3f}deg')
    return q, pe, re


def plan(kin, head, arm, limits, lift_height=.24):
    """Precompute and validate the entire path before issuing any motion."""
    q = np.asarray(arm,float).copy()
    initial = np.asarray(kin.ee_in_base(head,q),float)
    lift = initial.copy(); lift[2,3] = lift_height
    if initial[2,3] > lift_height:
        raise ValueError('Current EE is above preparation height; refusing automatic downward preparation')
    targets=[]
    count=max(1,int(np.ceil(abs(lift[2,3]-initial[2,3])/.002)))
    for f in np.linspace(0,1,count+1)[1:]:
        T=initial.copy();T[:3,3]=(1-f)*initial[:3,3]+f*lift[:3,3];targets.append(T)
    lift_steps=len(targets)
    goal=Rotation.from_euler('xyz',ORIGINAL_RPY_DEG,degrees=True).as_matrix()
    rotations=Slerp([0.,1.],Rotation.from_matrix(np.array([initial[:3,:3],goal])))
    angle=Rotation.from_matrix(goal@initial[:3,:3].T).magnitude()
    count=max(1,int(np.ceil(angle/np.deg2rad(1))))
    for f in np.linspace(0,1,count+1)[1:]:
        T=lift.copy();T[:3,:3]=rotations(float(f)).as_matrix();targets.append(T)
    commands=[];worst_pos=worst_rot=max_jump=0.
    for i,T in enumerate(targets):
        candidate,pe,re=solve_local(kin,head,q,T,limits)
        jump=float(np.max(np.abs(candidate-q)))
        if jump > np.deg2rad(10):
            raise ValueError(f'Preparation joint jump at step {i+1}')
        commands.append(np.r_[head,candidate]);q=candidate
        worst_pos=max(worst_pos,pe);worst_rot=max(worst_rot,re);max_jump=max(max_jump,jump)
    final=kin.ee_in_base(head,q)
    if np.linalg.norm(final[:3,3]-lift[:3,3])>.001 or Rotation.from_matrix(goal@final[:3,:3].T).magnitude()>np.deg2rad(1):
        raise ValueError('Final preparation pose did not converge')
    return commands, dict(steps=len(commands),lift_steps=lift_steps,max_position_error_mm=worst_pos*1000,
                         max_rotation_error_deg=np.rad2deg(worst_rot),max_joint_step_deg=np.rad2deg(max_jump),
                         final_joint_deg=np.rad2deg(q).tolist(),final_xyz=final[:3,3].tolist(),
                         final_rpy_deg=Rotation.from_matrix(final[:3,:3]).as_euler('xyz',degrees=True).tolist())


def compact_path(kin, initial, commands, limits, desired_steps=20, boundary=None):
    """Reduce sends, checking joint-linear chords against the dense FK path.

    The lift/rotation boundary is mandatory. Add points if 10deg jumps or
    3mm/1deg chord deviation would be exceeded; never relax those checks.
    This validates geometry, not the servo's physical interpolation/collisions.
    """
    if not isinstance(desired_steps,int) or desired_steps<2:
        raise ValueError('desired_steps must be an integer >=2')
    points=np.asarray([initial,*commands],float)
    if points.ndim!=2 or points.shape[1]!=8 or len(points)<2 or not np.isfinite(points).all():
        raise ValueError('Invalid dense path')
    if np.any(points<limits[:,0]) or np.any(points>limits[:,1]):
        raise ValueError('Dense path exceeds limits')
    if np.max(np.abs(points[:,:2]-points[0,:2]))>1e-9:
        raise ValueError('Dense path changes head')
    end=len(points)-1
    selected=set(np.rint(np.linspace(0,end,min(end,desired_steps)+1)).astype(int))
    if boundary is not None:
        if not 0<boundary<=end:raise ValueError('Invalid phase boundary')
        # Preserve phase boundary without needlessly increasing the budget.
        interior=sorted(selected-{0,end})
        if boundary not in selected and interior:selected.remove(min(interior,key=lambda x:abs(x-boundary)))
        selected.add(boundary)
    def valid(a,b):
        if np.max(np.abs(points[b,2:]-points[a,2:]))>np.deg2rad(10):return False
        # Include dense points and their midpoints, plus <=0.5deg chord samples.
        n=max(2*(b-a),int(np.ceil(np.max(np.abs(points[b]-points[a]))/np.deg2rad(.5))))
        for f in np.linspace(0,1,n+1):
            q=(1-f)*points[a]+f*points[b]
            x=a+f*(b-a);lo=min(int(x),end-1);t=x-lo
            ref=(1-t)*points[lo]+t*points[lo+1]
            A=kin.ee_in_base(q[:2],q[2:]);B=kin.ee_in_base(ref[:2],ref[2:])
            if np.linalg.norm(A[:3,3]-B[:3,3])>.003:return False
            if Rotation.from_matrix(A[:3,:3]@B[:3,:3].T).magnitude()>np.deg2rad(1):return False
        return True
    def split(a,b):
        if valid(a,b):return [b]
        if b-a<=1:raise ValueError('Dense segment fails compact-path check')
        mid=(a+b)//2
        return split(a,mid)+split(mid,b)
    indices=sorted(selected);kept=[]
    for a,b in zip(indices,indices[1:]):kept.extend(split(a,b))
    return [points[i].copy() for i in kept]
