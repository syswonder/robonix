#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Click-to-hover validation for D1 EDU. --dry-run never opens hardware."""
import argparse
import subprocess
import sys
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from geometry import load, project, inside
from preparation import solve_local, plan
from calibrate_handeye import ROOT, URDF, SERIAL, CAMERA


def pixel_target(calibration, uv, offset, margin_px=0.):
    H, plane, pixels, world, meta = calibration
    if len(uv)!=2 or not np.isfinite(uv).all() or not (0<=uv[0]<640 and 0<=uv[1]<480):
        raise ValueError('Click must be within the 640x480 camera image')
    if not np.isfinite(offset) or not .02 <= offset <= .15:
        raise ValueError('Hover offset must be 0.02..0.15m above the recorded reference plane')
    import cv2
    if not np.isfinite(margin_px) or not 0<=margin_px<=800:
        raise ValueError('Pixel margin must be 0..800')
    hull=cv2.convexHull(np.asarray(pixels,np.float32))
    distance=cv2.pointPolygonTest(hull,tuple(map(float,uv)),True)
    if distance < -margin_px:
        raise ValueError(f'Click {-distance:.1f}px outside calibration coverage; allowed margin={margin_px:g}px')
    xy = project(H, [uv])[0]
    R = Rotation.from_euler('xyz',meta['ee_rpy_rad']).as_matrix()
    point = np.r_[xy, float(plane @ np.r_[xy,1.])+offset]
    T = np.eye(4); T[:3,:3]=R
    # H maps to the chosen reference point, not necessarily the SDK EE origin.
    T[:3,3]=point-R@np.asarray(meta['reference_offset_ee_m'],float)
    if not np.isfinite(T).all():raise ValueError('Invalid target')
    return T


def goto_plan(kin, head, seed, target, limits):
    """Lift -> horizontal transit -> descend to hover, all planned first."""
    q=np.asarray(seed,float).copy(); start=kin.ee_in_base(head,q)
    clearance=max(float(start[2,3]),float(target[2,3]),.24)
    up=start.copy();up[2,3]=clearance
    across=target.copy();across[2,3]=clearance
    poses=[start,up,across,target];commands=[]
    for A,B in zip(poses,poses[1:]):
        angle=Rotation.from_matrix(B[:3,:3]@A[:3,:3].T).magnitude()
        count=max(1,int(np.ceil(np.linalg.norm(B[:3,3]-A[:3,3])/.002)),int(np.ceil(angle/np.deg2rad(1))))
        rotations=Slerp([0.,1.],Rotation.from_matrix(np.array([A[:3,:3],B[:3,:3]])))
        for f in np.linspace(0,1,count+1)[1:]:
            T=np.eye(4);T[:3,3]=(1-f)*A[:3,3]+f*B[:3,3];T[:3,:3]=rotations(float(f)).as_matrix()
            s,_,_=solve_local(kin,head,q,T,limits)
            if np.max(np.abs(s-q))>np.deg2rad(10):raise ValueError('Planned joint jump >10deg')
            commands.append(np.r_[head,s]);q=s
    F=kin.ee_in_base(head,q)
    if np.linalg.norm(F[:3,3]-target[:3,3])>.003:
        raise ValueError('Final target error exceeds 3mm')
    return commands


def execute(arm, commands, update):
    for i,cmd in enumerate(commands):
        tick=time.monotonic()
        update(f'Moving {i+1}/{len(commands)}; Q/ESC cancels and homes')
        q,_=arm.state()
        if np.max(np.abs(q[:2]-arm.head))>np.deg2rad(1):raise RuntimeError('Head moved')
        if np.max(np.abs(cmd[2:]-q[2:]))>np.deg2rad(10):
            arm.settled();q,_=arm.state()
            if np.max(np.abs(cmd[2:]-q[2:]))>np.deg2rad(10):raise RuntimeError('Tracking lag >10deg')
        previous=arm.last_target.copy();arm.dispatch(cmd,wait=False)
        duration=max(.05,float(np.max(np.abs(cmd[2:]-previous[2:])))/getattr(arm,'path_speed',.20))
        # UI and feedback time count toward pacing instead of being added to it.
        time.sleep(max(0.,duration-(time.monotonic()-tick)))
    arm.dispatch(commands[-1]);arm.settled()


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--calib',type=Path,default=None,help='Explicit calibration recommended; default selects latest .npz')
    p.add_argument('--device',default=SERIAL,required=not SERIAL);p.add_argument('--camera',default=CAMERA,required=not CAMERA)
    p.add_argument('--urdf',type=Path,default=URDF)
    p.add_argument('--z-offset',type=float,default=.05,help='Hover above recorded reference plane, metres (default .05)')
    p.add_argument('--pixel-margin',type=float,default=800.,help='Allow full 640x480 image by default; 0 restores sampled-hull restriction')
    p.add_argument('--dry-run',type=float,nargs=2,metavar=('U','V'),help='Plan one pixel offline, never connect devices')
    args=p.parse_args(argv)
    if args.calib is None:
        choices=sorted(ROOT.glob('*.npz'),key=lambda x:x.stat().st_mtime,reverse=True)
        if not choices:raise ValueError('No calibration file found')
        args.calib=choices[0]
    calibration=load(args.calib);meta=calibration[-1]
    if (meta.get('eye'),meta.get('width'),meta.get('height'),meta.get('image_geometry')) != ('left',640,480,'raw_left_eye'):
        raise ValueError('Expected raw left-eye 640x480 calibration')
    saved_urdf=Path(meta['urdf'])
    if args.urdf.resolve()!=saved_urdf.resolve():raise ValueError('URDF differs from calibration')
    if args.camera!=meta['camera_device']:raise ValueError('Camera differs from calibration')
    head=np.asarray(meta['head_rad'],float)
    print('Calibration:',args.calib)
    print('Restoring measured head degrees:',np.rad2deg(head).tolist())
    print('EE reference plane, not measured table height. Hover offset:',args.z_offset,'m')
    if not .02<=args.z_offset<=.15:raise ValueError('Offset must be 0.02..0.15m')
    if not np.isfinite(args.pixel_margin) or not 0<=args.pixel_margin<=800:raise ValueError('Pixel margin must be 0..800')
    if args.dry_run is not None:
        from edu_arm import model
        kin,n,limits=model(args.urdf)
        initial=np.deg2rad([0,-60,60,0,0,0]);prep,report=plan(kin,head,initial,limits)
        target=pixel_target(calibration,args.dry_run,args.z_offset,args.pixel_margin)
        commands=goto_plan(kin,head,prep[-1][2:],target,limits)
        print('Target EE metres:',target[:3,3].tolist(),'path steps:',len(commands),'No hardware opened.')
        return 0
    print('Real motion: initialize, restore head, prepare wrist. SPACE moves to selected pixel; Q/ESC homes.')
    if input('Type CONNECT to start hardware: ').strip()!='CONNECT':return 0
    probe=subprocess.run([sys.executable,'-c','import cv2; cv2.namedWindow("Display check"); cv2.waitKey(1); cv2.destroyAllWindows()'],
                         capture_output=True,text=True,timeout=10)
    if probe.returncode:raise RuntimeError('GUI unavailable; no devices connected. Use NoMachine. '+probe.stderr[-1000:])
    import cv2
    from camera import Camera
    from edu_arm import EduArm
    arm=cam=None;uv=[None];offset=args.z_offset
    window='D1 EDU click goto'
    def click(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN:uv[0]=(x,y)
    def display(message):
        image,_=cam.snapshot()
        cv2.polylines(image,[cv2.convexHull(np.asarray(calibration[2],np.int32))],True,(255,180,0),2)
        if uv[0] is not None:cv2.drawMarker(image,uv[0],(0,255,0),cv2.MARKER_CROSS,20,1)
        cv2.putText(image,message,(8,22),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,255),1)
        cv2.putText(image,f'Hover {offset*1000:.0f}mm | click + SPACE | Z/X +/-10mm | Q home',
                    (8,44),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,255),1)
        cv2.imshow(window,image)
        return cv2.waitKey(20)&0xff
    def update(message):
        key=display(message)
        if key in (27,ord('q')) or cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:
            raise RuntimeError('Cancelled; homing and closing')
    try:
        cam=Camera(args.camera);cv2.namedWindow(window);cv2.setMouseCallback(window,click)
        arm=EduArm(args.urdf,args.device);arm.initialize_example2()
        q,_=arm.state();q[:2]=head
        arm.dispatch(q,timeout=30.0);arm.head=head.copy();arm.settled()
        # Initialization uses Example2 arrival tolerance; poll real feedback
        # until the calibrated view is inside 1deg instead of checking once.
        arm.wait_head(head)
        arm.prepare_original(update=lambda i,n:update(f'Preparing {i}/{n}'))
        # Restore exact saved wrist direction, which may include manual fine tuning.
        q,T=arm.settled();T[:3,:3]=Rotation.from_euler('xyz',meta['ee_rpy_rad']).as_matrix()
        alignment=goto_plan(arm.kin,arm.head,q[2:],T,arm.limits)
        execute(arm,alignment,update);arm.lock_head()
        if np.max(np.abs(np.rad2deg(arm.head-head)))>1.0:
            raise RuntimeError('Camera head drifted from saved calibration view; refusing click test')
        print('Ready. Click a new corner, then SPACE to move. No hand/CAN commands.')
        while True:
            key=display('Ready: select a corner inside calibrated area')
            if key in (27,ord('q')) or cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:break
            if key in (ord('z'),ord('x')):
                offset=float(np.clip(offset+(.01 if key==ord('z') else -.01),.02,.15))
                print('Hover offset:',offset,'m; press SPACE to apply')
            if key==32 and uv[0] is not None:
                try:
                    target=pixel_target(calibration,uv[0],offset,args.pixel_margin)
                    if not inside(calibration[2],uv[0]):
                        print('Extrapolated target: click outside sampled hull; calibration accuracy is unverified here')
                    q,_=arm.settled()
                    commands=goto_plan(arm.kin,arm.head,q[2:],target,arm.limits)
                    print('Pixel',uv[0],'target EE metres',target[:3,3].tolist(),'steps',len(commands))
                except ValueError as e:
                    print('Rejected before movement:',e);continue
                execute(arm,commands,update)
                q,actual=arm.settled()
                print('Reached EE metres:',actual[:3,3].tolist(),'; check real finger alignment, not just image overlap')
    finally:
        try:
            if arm is not None:arm.close()
        finally:
            if cam is not None:cam.close()
            cv2.destroyAllWindows()
    return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,RuntimeError,OSError,subprocess.TimeoutExpired) as e:
        print('Error:',e,file=sys.stderr);raise SystemExit(1)
