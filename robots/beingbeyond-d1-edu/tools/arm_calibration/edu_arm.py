# SPDX-License-Identifier: MulanPSL-2.0
"""SDK adapter. Constructing EduArm connects hardware; importing does not."""
import math
import time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

EXAMPLE2_INITIAL_DEG = [0., 0., 0., -60., 60., 0., 0., 0.]
POSITION_TOL_DEG = 10.0
VELOCITY_TOL_DEG_S = 20.0


class NotSettled(ValueError):
    """Valid feedback, but outside the configured settling thresholds."""


def model(urdf):
    from beingbeyond_d1_edu_sdk.pin_kinematics import D1Kinematics, D1KinematicsConfig
    kin = D1Kinematics(D1KinematicsConfig(urdf_path=str(urdf), base_link='link0', ee_link='ee'))
    names = list(kin.head_joint_names) + list(kin.arm_joint_names)
    joints = {j.attrib['name']: j for j in ET.parse(urdf).getroot().findall('joint')}
    limits = np.array([[float(joints[n].find('limit').attrib[k]) for k in ('lower', 'upper')] for n in names])
    if len(names) != 8 or not np.isfinite(limits).all() or np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError('Invalid 8-joint URDF limits')
    return kin, names, limits


class EduArm:
    def __init__(self, urdf, device, example2_profile=False):
        self.robot = None
        self.kin, names, self.limits = model(urdf)
        from beingbeyond_d1_edu_sdk.head_arm import HeadArmRobot
        profile=dict(default_vel_rad=0.3,default_acc_rad=0.3)
        if example2_profile:
            # examples/2_control_head_arm.py uses SDK defaults and return_delay=0.
            profile=dict(default_vel_rad=math.radians(60),default_acc_rad=math.radians(60),return_delay=0)
        self.path_speed=math.radians(30) if example2_profile else .20
        self.robot = HeadArmRobot(urdf_path=str(urdf), dev=device, baudrate=1000000,**profile)
        try:
            if list(self.robot.joint_names) != names:
                raise ValueError('SDK joint order differs from URDF')
            q, _ = self.state()
            self.head = q[:2].copy()
            self.start_T = self.pose(q)
            self.last_target = q.copy()
            self.locked = False
        except BaseException:
            self.close()
            raise

    def state(self):
        q, dq = (np.asarray(x, float) for x in self.robot.get_positions_and_velocities())
        if q.shape != (8,) or dq.shape != (8,) or not np.isfinite(q).all() or not np.isfinite(dq).all():
            raise ValueError('Malformed SDK feedback')
        return q, dq

    def pose(self, q):
        h, a = self.kin.split_q(q)
        T = np.asarray(self.kin.ee_in_base(h, a), float)
        if T.shape != (4, 4) or not np.isfinite(T).all():
            raise ValueError('Malformed SDK FK')
        return T

    def checked(self):
        q, dq = self.state()
        if getattr(self, 'locked', False) and np.max(np.abs(q[:2] - self.head)) > math.radians(1):
            raise ValueError('Head differs from locked calibration pose: expected_deg=' +
                             str(np.round(np.rad2deg(self.head),2).tolist()) + '; actual_deg=' +
                             str(np.round(np.rad2deg(q[:2]),2).tolist()))
        if (np.max(np.abs(dq)) > math.radians(VELOCITY_TOL_DEG_S) or
                np.max(np.abs(q - self.last_target)) > math.radians(POSITION_TOL_DEG)):
            raise NotSettled(
                'Robot not settled: error_deg=' + str(np.round(np.rad2deg(q-self.last_target),2).tolist()) +
                '; velocity_deg_s=' + str(np.round(np.rad2deg(dq),2).tolist()) +
                f'; limits={POSITION_TOL_DEG:g}deg/{VELOCITY_TOL_DEG_S:g}deg/s')
        return q, self.pose(q)

    def settled(self, timeout=2.0):
        """Recheck feedback after SDK arrival; never resend the motion command."""
        deadline = time.monotonic() + timeout
        consecutive = 0
        detail = 'No stable feedback'
        while True:
            try:
                result = self.checked()
                consecutive += 1
                if consecutive >= 3:
                    return result
            except NotSettled as e:
                consecutive = 0
                detail = str(e)
            # Head drift, malformed data and transport failures are not retried.
            if time.monotonic() >= deadline:
                raise RuntimeError('Feedback did not stay within settling limits for 3 readings: ' + detail)
            time.sleep(0.05)

    def wait_head(self, target, tol_deg=1.0, timeout=5.0, stable_count=3, poll_s=0.1):
        """Wait until measured head joints stay within tol_deg of target.

        SDK arrival uses the loose POSITION_TOL_DEG, so a 1deg view check run
        immediately after dispatch can race the still-moving head. This poll
        only reads feedback; it never resends a motion command."""
        target = np.asarray(target, float)
        if target.shape != (2,) or not np.isfinite(target).all():
            raise ValueError('Invalid head target')
        if not (0 < tol_deg <= POSITION_TOL_DEG):
            raise ValueError('Head tolerance must be within (0, 10] deg')
        timeout = float(timeout)
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Timeout must be positive and finite')
        if not (isinstance(stable_count, int) and stable_count >= 1):
            raise ValueError('stable_count must be a positive integer')
        deadline = time.monotonic() + timeout
        stable = 0
        error_deg = np.full(2, np.inf)
        while True:
            q, _ = self.state()
            error_deg = np.rad2deg(q[:2] - target)
            stable = stable + 1 if np.max(np.abs(error_deg)) <= tol_deg else 0
            if stable >= stable_count:
                return q, error_deg
            if time.monotonic() >= deadline:
                raise RuntimeError('Head view not restored within ' + f'{tol_deg:g}deg: ' +
                                   'target_deg=' + str(np.round(np.rad2deg(target), 2).tolist()) +
                                   '; actual_deg=' + str(np.round(np.rad2deg(q[:2]), 2).tolist()) +
                                   '; error_deg=' + str(error_deg.round(2).tolist()))
            time.sleep(poll_s)

    def dispatch(self, cmd, timeout=8.0, wait=True):
        # EDU Cython core requires a Python float, even for whole seconds.
        timeout = float(timeout)
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Timeout must be positive and finite')
        cmd = np.asarray(cmd, float)
        if cmd.shape != (8,) or not np.isfinite(cmd).all():
            raise ValueError('Invalid joint command')
        if np.any(cmd < self.limits[:, 0]) or np.any(cmd > self.limits[:, 1]):
            raise ValueError('Joint command exceeds URDF limits')
        self.last_target = cmd.copy()
        self.robot.set_positions(cmd.tolist())
        if not wait:
            return
        reached = self.robot.wait_until_reached(cmd.tolist(), active_joint_indices=range(8),
                    pos_tol_deg=POSITION_TOL_DEG, vel_tol_deg_s=VELOCITY_TOL_DEG_S, timeout_s=timeout)
        if reached is None:
            details = 'Feedback unavailable'
            try:
                q, dq = self.state()
                details = ('target_deg=' + str(np.round(np.rad2deg(cmd), 2).tolist()) +
                           '; actual_deg=' + str(np.round(np.rad2deg(q), 2).tolist()) +
                           '; error_deg=' + str(np.round(np.rad2deg(q-cmd), 2).tolist()) +
                           '; velocity_deg_s=' + str(np.round(np.rad2deg(dq), 2).tolist()))
            except Exception as e:
                details += ': ' + str(e)
            raise RuntimeError('SDK wait returned None (timeout OR lack of progress), '
                               f'limit={timeout:g}s, position tolerance={POSITION_TOL_DEG:g}deg, '
                               f'speed tolerance={VELOCITY_TOL_DEG_S:g}deg/s. '
                               + details + '. Command may still be executing; ending session.')

    def initialize_example2(self, keep_current_head=False):
        cmd = np.deg2rad(EXAMPLE2_INITIAL_DEG)
        if keep_current_head:
            current, _ = self.state()
            cmd[:2] = current[:2]
        print('Moving to SDK Example 2 arm pose; head target degrees:',
              np.round(np.rad2deg(cmd[:2]), 2).tolist(),
              '(current head)' if keep_current_head else '(zero)')
        self.dispatch(cmd, timeout=30.0)
        self.head = cmd[:2].copy()
        q, T = self.settled()
        self.start_T = T.copy()
        self.locked = False

    def adjust_head(self, axis, delta_rad):
        if self.locked:
            raise ValueError('Head locked for calibration; restart to change view')
        if axis not in (0, 1) or not np.isfinite(delta_rad) or abs(delta_rad) > math.radians(2.01):
            raise ValueError('Invalid head adjustment')
        q, _ = self.checked()
        cmd = q.copy()  # Hold measured arm joints, change one head joint only.
        # Accumulate targets even if feedback is still inside arrival tolerance.
        cmd[axis] = self.last_target[axis] + delta_rad
        self.dispatch(cmd)
        self.head = cmd[:2].copy()
        # Deliberately settled only against the 10deg arrival tolerance:
        # repeated key presses accumulate targets while the head is still
        # inside arrival tolerance (covered by test_offline head tests).
        self.settled()

    def lock_head(self):
        q, T = self.settled()
        self.head = q[:2].copy()  # Save measured pose, not just requested angles.
        self.start_T = T.copy()
        self.target_T = T.copy()
        self.locked = True
        return q, T

    def prepare_original(self, update=None, smooth=False, send_steps=None):
        from preparation import plan
        q, _ = self.settled()
        self.head = q[:2].copy()
        print('Planning original D1 lift/rotate sequence (EDU height 0.24m, RPY 178/61/-175)...')
        commands, report = plan(self.kin, self.head, q[2:], self.limits)
        print('Entire preparation path checked:', report)
        if send_steps is not None:
            from preparation import compact_path
            from test_click_goto import execute
            commands=compact_path(self.kin,q,commands,self.limits,send_steps,report['lift_steps'])
            report['sent_steps']=len(commands)
            print('Preparation sends after chord checks:',len(commands),'requested:',send_steps)
            execute(self,commands,lambda message:update(0,len(commands)) if update else None)
            q,T=self.settled();self.start_T=T.copy();self.target_T=T.copy();self.prefer_numeric=True
            return report
        if smooth:
            self._stream_preparation(q, commands, update)
            q, T = self.settled()
            self.start_T = T.copy()
            self.target_T = T.copy()
            self.prefer_numeric = True
            return report
        # No preparation movement occurs until the entire sequence has passed.
        for i, cmd in enumerate(commands):
            if update is not None:
                update(i+1, len(commands))
            # Stream the already validated small targets; do not stop at each
            # waypoint. Check tracking lag before sending the next target.
            measured, _ = self.state()
            if np.max(np.abs(measured[:2]-self.head))>np.deg2rad(1):
                raise RuntimeError('Head moved during preparation')
            if np.max(np.abs(cmd[2:]-measured[2:])) > np.deg2rad(10):
                self.settled()
                measured, _ = self.state()
                if np.max(np.abs(cmd[2:]-measured[2:])) > np.deg2rad(10):
                    raise RuntimeError('Actual preparation tracking lag exceeds 10deg; ending session')
            previous = self.last_target.copy()
            self.dispatch(cmd, wait=False)
            # Pace targets below the configured 0.3rad/s profile, avoiding a
            # burst of queued goals while preserving continuous motion.
            time.sleep(max(.05,float(np.max(np.abs(cmd[2:]-previous[2:])))/.20))
        # One final blocking wait, rather than stopping at every waypoint.
        self.dispatch(commands[-1])
        q, T = self.settled()
        self.start_T = T.copy()
        self.target_T = T.copy()
        self.prefer_numeric = True
        return report

    def _stream_preparation(self, initial, commands, update):
        """Time-interpolate checked waypoints; keep UI work out of each tick.

        This uses the existing SDK position API, not a firmware trajectory API.
        Joint-linear interpolation stays within the checked endpoint limits.
        """
        points = np.asarray([initial, *commands], float)
        if points.ndim != 2 or points.shape[1] != 8 or len(points)<2 or not np.isfinite(points).all():
            raise ValueError('Invalid preparation path')
        if np.any(points < self.limits[:,0]) or np.any(points > self.limits[:,1]):
            raise ValueError('Preparation path exceeds URDF limits')
        jumps = np.max(np.abs(np.diff(points[:,2:], axis=0)), axis=1)
        if np.any(jumps > np.deg2rad(10)):
            raise ValueError('Preparation joint jump >10deg')
        # Same 0.20rad/s pacing as before, sampled every 20ms instead of
        # restarting a small goal followed by a full sleep plus camera delay.
        times = np.r_[0., np.cumsum(np.maximum(.05, jumps/.20))]
        start = time.monotonic(); next_ui = 0.
        while True:
            elapsed = time.monotonic()-start
            index = min(int(np.searchsorted(times, elapsed, side='right')), len(points)-1)
            if update is not None and elapsed >= next_ui:
                update(index, len(commands))
                next_ui = time.monotonic()-start+.1
            # Recompute after GUI/transport work so its time is not added to
            # every waypoint's nominal duration.
            elapsed = min(time.monotonic()-start, times[-1])
            cmd = np.array([np.interp(elapsed, times, points[:,j]) for j in range(8)])
            measured, _ = self.state()
            if np.max(np.abs(measured[:2]-self.head)) > np.deg2rad(1):
                raise RuntimeError('Head moved during preparation')
            if np.max(np.abs(cmd[2:]-measured[2:])) > np.deg2rad(10):
                raise RuntimeError('Actual preparation tracking lag exceeds 10deg; ending session')
            # Never skip far ahead after a delayed GUI or serial call.
            if np.max(np.abs(cmd[2:]-self.last_target[2:])) > np.deg2rad(10):
                raise RuntimeError('Preparation stream delayed; target jump exceeds 10deg')
            self.dispatch(cmd, wait=False)
            if elapsed >= times[-1]:break
            time.sleep(.02)
        self.dispatch(commands[-1])

    def rotate_wrist(self, axis, degrees):
        if not self.locked:
            raise ValueError('Lock the camera and complete preparation first')
        if axis not in (0,1,2) or not np.isfinite(degrees) or abs(degrees)>5:
            raise ValueError('Invalid wrist adjustment')
        q, _ = self.checked()
        target = self.target_T.copy()
        vector = np.zeros(3); vector[axis]=np.deg2rad(degrees)
        target[:3,:3]=Rotation.from_rotvec(vector).as_matrix()@target[:3,:3]
        from preparation import solve_local
        solved, _, _ = solve_local(self.kin,self.head,q[2:],target,self.limits)
        if np.max(np.abs(solved-q[2:]))>np.deg2rad(10):
            raise ValueError('Wrist IK joint step exceeds 10deg')
        self.dispatch(np.r_[self.head,solved]);self.settled()
        # Translation bounds keep their original centre; update only orientation.
        self.start_T[:3,:3]=target[:3,:3]
        self.target_T=target

    def nudge(self, delta, *, lateral_limit_m=0.25):
        if not self.locked:
            raise ValueError('Adjust camera view and press H before moving/sampling')
        q, actual = self.checked()
        target = getattr(self, 'target_T', self.start_T).copy()
        target[:3, 3] += delta
        # Keep wrist orientation measured when the view was locked.
        target[:3, :3] = self.start_T[:3, :3]
        if not math.isfinite(lateral_limit_m) or not 0 < lateral_limit_m <= 0.40:
            raise ValueError('Invalid lateral session limit')
        if np.any(np.abs(target[:3, 3] - self.start_T[:3, 3]) >
                  np.array([0.25, lateral_limit_m, 0.10]) + 1e-9):
            raise ValueError(f'Outside session travel bounds: +/-25cm X, +/-{lateral_limit_m*100:g}cm Y, +/-10cm Z')
        h, a = self.kin.split_q(q)
        if getattr(self, 'prefer_numeric', False):
            from preparation import solve_local
            solved, _, _ = solve_local(self.kin,h,a,target,self.limits)
        else:
            _, solved, _, _ = self.kin.ik_T_ee_with_arm_only(target, h, a)
        solved = np.asarray(solved, float)
        if solved.shape != (6,) or not np.isfinite(solved).all():
            raise ValueError('Invalid IK result')
        cmd = np.r_[self.head, solved]
        if np.any(cmd < self.limits[:, 0]) or np.any(cmd > self.limits[:, 1]):
            raise ValueError('IK exceeds joint limits')
        achieved = self.pose(cmd)
        pos_err = np.linalg.norm(achieved[:3, 3] - target[:3, 3])
        rot_err = Rotation.from_matrix(target[:3, :3] @ achieved[:3, :3].T).magnitude()
        if pos_err > 0.003 or rot_err > math.radians(3):
            raise ValueError(f'IK rejected: {pos_err*1000:.1f}mm, {math.degrees(rot_err):.1f}deg')
        if np.max(np.abs(cmd[2:] - q[2:])) > math.radians(10):
            raise ValueError('IK joint jump >10 degrees')
        # Track dispatched target even if waiting fails: do not allow sampling
        # at an intermediate pose after a timed-out command.
        self.dispatch(cmd)
        self.target_T = target.copy()
        self.settled()

    def close(self):
        if self.robot is not None:
            print('Returning to SDK home pose, then releasing torque and closing serial.')
            self.robot.home_and_close()
            self.robot = None
