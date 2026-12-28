#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""D1 EDU keyboard calibration, inspired by syswonder's D1 calibration tools.
No hardware is opened unless the explicit live subcommand is selected.
"""
import argparse
import json
import os
import sys
import tempfile
import time
from pathlib import Path
import numpy as np
from geometry import save, load, project, inside

ROOT = Path(__file__).resolve().parent
from beingbeyond_d1_edu_sdk.urdf_path import get_default_urdf_path
URDF = Path(get_default_urdf_path())
# Device paths differ per unit: read from the deployment environment, else --device / --camera.
SERIAL = os.environ.get('D1_ARM_DEVICE', '')
CAMERA = os.environ.get('D1_CAMERA_DEVICE', '')


def write_samples(output, pixels, world, meta):
    """Replace the session snapshot only after its complete JSON is written."""
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    raw = output.with_name('samples_' + str(int(meta['timestamp'] * 1000)) + '.json')
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=raw.parent,
                                         prefix='.samples_', suffix='.tmp', delete=False) as f:
            temporary = Path(f.name)
            json.dump(dict(pixel_pts=pixels, world_pts=world, metadata=meta), f, indent=2)
        temporary.replace(raw)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return raw


def metadata(args, head, rpy):
    return dict(schema='d1_edu_planar_v1', frame='link0', units='m', head_units='rad',
                head_rad=list(map(float, head)), ee_rpy_rad=list(map(float, rpy)),
                width=640, height=480, eye='left', image_geometry='raw_left_eye',
                camera_device=args.camera, urdf=str(args.urdf.resolve()),
                reference_offset_ee_m=list(args.reference_offset),
                mapping='clicked reference-plane pixel -> reference point XY in link0',
                height_note='plane is the chosen reference point plane; with zero offset it is EE plane, not necessarily table',
                timestamp=time.time(), perspective_height_compensation=False)


def run_live(args):
    # All device-related imports and constructors are confined to this path.
    import cv2
    from scipy.spatial.transform import Rotation
    from edu_arm import EduArm
    from camera import Camera
    print('Live mode connects serial and camera. SDK startup may affect torque.')
    print('Startup moves arm to Example 2 pose; head target:', 'current feedback' if getattr(args, 'keep_current_head', False) else 'zero')
    print('I/K=pitch +/-2deg, J/L=yaw +/-2deg. H locks view, then lifts EE to 0.24m and rotates wrist to RPY 178/61/-175.')
    print('Exit/exception calls home_and_close: real homing motion, then torque release.')
    print('No hand/CAN control or drag mode. Stop other SDK/Robonix owners; keep homing path clear.')
    if input('Type CONNECT to open hardware: ').strip() != 'CONNECT':
        return
    # Test Qt in an isolated process before connecting any device. Qt abort()
    # bypasses Python finally blocks, so a failed display must be caught here.
    import subprocess
    probe = subprocess.run([sys.executable,'-c',
        'import cv2; cv2.namedWindow("Display check"); cv2.waitKey(1); cv2.destroyAllWindows()'],
        capture_output=True, text=True, timeout=10)
    if probe.returncode:
        raise RuntimeError('Cannot open GUI; no devices connected. Run in NoMachine desktop terminal. '+probe.stderr[-1500:])
    arm = cam = None
    pixels, world = [], []
    pending = [None]
    step_m = .005
    def click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and arm is not None and arm.locked:
            pending[0] = (x, y)
    def reference(T):
        return T[:3, 3] + T[:3, :3] @ np.asarray(args.reference_offset)
    def preparing(i, total):
        image,_=cam.snapshot()
        cv2.putText(image,f'Preparing wrist {i}/{total}; Q/ESC: home and exit',(10,30),
                    cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,255),1)
        cv2.imshow(window,image)
        if cv2.waitKey(1)&0xff in (27,ord('q')):
            raise RuntimeError('Preparation cancelled; returning home')
    try:
        # Camera first: camera failure must not open the serial controller.
        cam = Camera(args.camera)
        arm = EduArm(args.urdf, args.device)
        arm.initialize_example2(keep_current_head=getattr(args, 'keep_current_head', False))
        meta = None
        window = 'D1 EDU calibration'
        cv2.namedWindow(window)
        cv2.setMouseCallback(window, click)
        print('First adjust view with I/K/J/L, then H to lock (cannot unlock within session).')
        print('H starts automatic lift/rotate, then calibration. Before first sample: T/G roll, F/V pitch, B/N yaw +/-5deg.')
        print('After preparation: WASD=XY, Z/X=up/down; 1/2/3=2/5/10mm; SPACE=record; U=undo; C=save; Q/ESC=home and exit')
        print('Keep the same finger/hand reference, hand shape and wrist direction throughout.')
        while True:
            image, _ = cam.snapshot()
            q, dq = arm.state()
            T = arm.pose(q)
            p = reference(T)
            for i, uv in enumerate(pixels):
                cv2.circle(image, uv, 4, (255, 100, 0), -1)
                cv2.putText(image, str(i+1), uv, cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 100, 0), 1)
            if pending[0] is not None:
                cv2.drawMarker(image, pending[0], (0, 255, 0), cv2.MARKER_CROSS, 16, 1)
            cv2.putText(image, f'XYZ {p[0]:.3f} {p[1]:.3f} {p[2]:.3f} | pairs {len(pixels)}',
                        (10, 22), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 0), 1)
            status = 'CALIBRATION: view locked' if arm.locked else 'SETUP: I/K pitch, J/L yaw; H lock'
            cv2.putText(image, status, (10, 46), cv2.FONT_HERSHEY_SIMPLEX, .5, (0,255,255), 1)
            cv2.putText(image, f'Head yaw={np.rad2deg(q[0]):.1f} pitch={np.rad2deg(q[1]):.1f} deg',
                        (10, 70), cv2.FONT_HERSHEY_SIMPLEX, .5, (0,255,255), 1)
            cv2.putText(image, f'Step {step_m*1000:g}mm | 1=2mm 2=5mm 3=10mm',
                        (10,94), cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,255),1)
            cv2.imshow(window, image)
            key = cv2.waitKey(20) & 0xff
            if key in (27, ord('q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in map(ord, '123'):
                step_m = {'1':.002,'2':.005,'3':.010}[chr(key)]
                print(f'Step set to {step_m*1000:g}mm')
            elif key in map(ord, 'ikjl'):
                axis, sign = {'i':(1,1), 'k':(1,-1), 'j':(0,1), 'l':(0,-1)}[chr(key)]
                try:
                    arm.adjust_head(axis, np.deg2rad(sign*2))
                    print('Head target degrees:', np.round(np.rad2deg(arm.head),2).tolist())
                except ValueError as e:
                    print('Rejected:', e)
            elif key == ord('h') and not arm.locked:
                try:
                    arm.prepare_original(update=preparing)
                    q, T = arm.lock_head()
                    meta = metadata(args, arm.head, Rotation.from_matrix(T[:3,:3]).as_euler('xyz'))
                    pending[0] = None
                    print('View locked; head degrees:', np.rad2deg(arm.head), '; calibration enabled')
                except ValueError as e:
                    print('Not locked:', e)
            elif key in map(ord,'tgfvbn'):
                if not arm.locked:
                    print('Press H to prepare wrist first')
                elif pixels:
                    print('Wrist locked after first sample; start a new session to change orientation')
                else:
                    axis,sign={'t':(0,1),'g':(0,-1),'f':(1,1),'v':(1,-1),'b':(2,1),'n':(2,-1)}[chr(key)]
                    try:
                        arm.rotate_wrist(axis,sign*5)
                        meta['ee_rpy_rad']=Rotation.from_matrix(arm.target_T[:3,:3]).as_euler('xyz').tolist()
                        pending[0]=None
                    except ValueError as e:
                        print('Rejected:',e)
            elif not arm.locked and key in map(ord, 'wasdzxuc '):
                print('Adjust view first, then press H to start calibration')
            elif key in map(ord, 'wasdzx'):
                delta = np.zeros(3)
                axis, sign = {'w':(0,1), 's':(0,-1), 'a':(1,1), 'd':(1,-1), 'z':(2,1), 'x':(2,-1)}[chr(key)]
                delta[axis] = sign * step_m
                try:
                    arm.nudge(delta, lateral_limit_m=0.40)
                    print('EE target metres:', np.round(arm.target_T[:3,3],4).tolist())
                except ValueError as e:
                    print('Rejected:', e)
                # Timeout/communication errors leave the loop; no more commands.
            elif key == ord('u') and pixels:
                write_samples(args.output, pixels[:-1], world[:-1], meta)
                pixels.pop(); world.pop()
                print('Removed last sample')
            elif key == 32:
                if pending[0] is None:
                    print('Click a new reference point first'); continue
                try:
                    q, T = arm.checked()
                    angle = Rotation.from_matrix(arm.start_T[:3, :3] @ T[:3, :3].T).magnitude()
                    if angle > np.deg2rad(5):
                        raise ValueError('Wrist orientation changed')
                    if pending[0] in pixels:
                        raise ValueError('Duplicate pixel')
                    pixels.append(pending[0]); world.append(reference(T).tolist())
                    pending[0] = None
                    # Recoverable raw session: always written before fitting.
                    raw = write_samples(args.output, pixels, world, meta)
                    print(f'Pair {len(pixels)}: {pixels[-1]} -> {world[-1]} | {raw}')
                except ValueError as e:
                    print('Not recorded:', e)
            elif key == ord('c'):
                try:
                    path, errors = save(args.output, pixels, world, meta, args.max_error_mm)
                    print(f'Saved {path}; training mean={errors.mean():.2f}, max={errors.max():.2f} mm. Validate independent points!')
                    print(f'Head angles automatically saved: {path.with_suffix(".head.json")}')
                except ValueError as e:
                    print('Not saved:', e)
    finally:
        try:
            if arm is not None:
                arm.close()
        finally:
            if cam is not None:
                cam.close()
            cv2.destroyAllWindows()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    live = sub.add_parser('live', help='Explicitly connect camera and arm; interactive confirmation required')
    live.add_argument('--keep-current-head', action='store_true', help='Hold measured head angles during arm initialization')
    live.add_argument('--device', default=SERIAL, required=not SERIAL)
    live.add_argument('--camera', default=CAMERA, required=not CAMERA)
    live.add_argument('--urdf', type=Path, default=URDF)
    live.add_argument('--output', type=Path, default=ROOT/'handeye_calib.npz')
    live.add_argument('--reference-offset', type=float, nargs=3, default=[0.,0.,0.], metavar=('X','Y','Z'), help='Reference point offset in EE frame (m); default records EE')
    live.add_argument('--max-error-mm', type=float, default=10.)
    solve = sub.add_parser('fit', help='Fit saved sample JSON offline')
    solve.add_argument('samples', type=Path)
    solve.add_argument('--output', type=Path, default=ROOT/'handeye_calib.npz')
    solve.add_argument('--max-error-mm', type=float, default=10.)
    check = sub.add_parser('project', help='Print pixel -> XY; never connects devices')
    check.add_argument('calibration', type=Path)
    check.add_argument('uv', type=float, nargs=2)
    verify = sub.add_parser('validate', help='Independent labelled points JSON; offline')
    verify.add_argument('calibration', type=Path)
    verify.add_argument('samples', type=Path)
    sdk = sub.add_parser('check-sdk', help='Load EDU kinematics and do FK/IK only; no controller constructed')
    sdk.add_argument('--urdf', type=Path, default=URDF)
    prep = sub.add_parser('check-preparation',help='Compute full original-style preparation and local XYZ checks offline')
    prep.add_argument('--urdf',type=Path,default=URDF)
    args = parser.parse_args(argv)
    if hasattr(args, 'max_error_mm') and (not np.isfinite(args.max_error_mm) or args.max_error_mm <= 0):
        parser.error('--max-error-mm must be positive and finite')
    if args.mode == 'live':
        if not np.isfinite(args.reference_offset).all():
            parser.error('Reference offset must be finite')
        run_live(args)
    elif args.mode == 'fit':
        data = json.loads(args.samples.read_text(encoding='utf-8'))
        path, errors = save(args.output, data['pixel_pts'], data['world_pts'], data['metadata'], args.max_error_mm)
        print(f'{path}: mean {errors.mean():.3f} mm, max {errors.max():.3f} mm (training only)')
        print(f'Head angles automatically saved: {path.with_suffix(".head.json")}')
    elif args.mode in ('project', 'validate'):
        H, plane, pixels, world, meta = load(args.calibration)
        if args.mode == 'project':
            if not inside(pixels, args.uv):
                raise ValueError('Pixel outside sampled area; refusing extrapolation')
            xy = project(H, [args.uv])[0]
            z = float(plane @ np.r_[xy, 1.])
            print(f'link0: x={xy[0]:.6f}m y={xy[1]:.6f}m reference_plane_z={z:.6f}m')
            print(meta['height_note'])
        else:
            data = json.loads(args.samples.read_text(encoding='utf-8'))
            p, w = np.asarray(data['pixel_pts'], float), np.asarray(data['world_pts'], float)
            if p.ndim != 2 or p.shape[1] != 2 or len(p) == 0 or w.shape != (len(p),3) or not np.isfinite(w).all():
                raise ValueError('Invalid validation point arrays')
            if any(not inside(pixels, uv) for uv in p):
                raise ValueError('Validation point outside sampled area')
            if any(np.linalg.norm(pixels-uv, axis=1).min() < 1e-6 for uv in p):
                raise ValueError('Validation points must differ from training points')
            e = np.linalg.norm(project(H,p)-w[:,:2], axis=1)*1000
            print(f'Independent XY errors mm: {e.tolist()}; mean={e.mean():.2f}, max={e.max():.2f}')
    elif args.mode == 'check-preparation':
        from edu_arm import model
        from preparation import plan, solve_local
        kin,names,limits=model(args.urdf)
        h=np.zeros(2); a=np.deg2rad([0,-60,60,0,0,0])
        commands,report=plan(kin,h,a,limits)
        seed=commands[-1][2:];T=kin.ee_in_base(h,seed)
        for axis in range(3):
            for delta in (-.01,-.005,.005,.01):
                goal=T.copy();goal[axis,3]+=delta
                q,pe,re=solve_local(kin,h,seed,goal,limits)
                print('XYZ'[axis],delta,'error_mm',pe*1000,'rotation_deg',np.rad2deg(re))
        print(json.dumps(report,indent=2));print('No hardware opened; collision clearance is not checked.')
    else:
        from edu_arm import model
        kin, names, limits = model(args.urdf)
        q = np.deg2rad([0,0,0,-60,60,0,0,0])
        h,a = kin.split_q(q)
        T = kin.ee_in_base(h,a)
        _, solution, _, _ = kin.ik_T_ee_with_arm_only(T,h,a)
        achieved = kin.ee_in_base(h,solution)
        error = np.linalg.norm(achieved[:3,3]-T[:3,3])
        angle = np.arccos(np.clip((np.trace(T[:3,:3] @ achieved[:3,:3].T)-1)/2,-1,1))
        if not np.isfinite(achieved).all() or error > .003 or angle > np.deg2rad(3):
            raise ValueError('Offline FK/IK consistency failed')
        print(f'EDU model OK: {names}; FK/IK position error {error*1000:.4f} mm. No hardware opened.')
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, RuntimeError, OSError) as e:
        print(f'Error: {e}', file=sys.stderr)
        raise SystemExit(1)
