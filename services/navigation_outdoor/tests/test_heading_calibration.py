import math
from types import SimpleNamespace as S

import pytest

from outdoor_nav.heading_calibration import StraightSurvey, forward_obstacle


def geo(x=0., y=0., yaw=.4, stamp=1.):
    return dict(pose=dict(x=x, y=y, yaw=yaw), diagnostic={'fix_at':stamp},
                coordinate_reference={'reference_point':'gnss_antenna', 'map_id':'field'},
                rtk={'horizontal_accuracy_m':.02}, heading_calibration={'offset_rad':.1, 'enabled':True})


def test_confirmation_token_is_required_and_single_use():
    survey = StraightSurvey()
    token = survey.prepare(0)['token']
    with pytest.raises(ValueError):
        survey.start('wrong', geo(), 1)
    assert not survey.active
    survey.start(token, geo(), 1)
    assert survey.active
    survey.fail('cancel', canceled=True)
    with pytest.raises(ValueError):
        survey.start(token, geo(), 2)
    token = survey.prepare(0)['token']
    with pytest.raises(ValueError):
        survey.start(token, geo(), 61)


def test_ten_metre_survey_stops_before_fitting_and_handles_angle_wrap():
    survey = StraightSurvey()
    token = survey.prepare(0)['token']
    # Travel west, while the old heading wraps across +/- pi.
    survey.start(token, geo(yaw=math.pi-.02), 1)
    for i in range(1, 101):
        yaw = math.pi-.02 if i % 2 else -math.pi+.02
        speed = survey.tick(geo(-i*.1, yaw=yaw, stamp=i+1), i+1, False, 1., False, i)
        assert speed == (.4 if i < 100 else 0.)
    assert survey.phase == 'stopping' and survey.result is None
    survey.tick(geo(-10., yaw=math.pi, stamp=102), 102, True, 1., False, 52)
    assert survey.phase == 'stopping'
    survey.tick(geo(-10., yaw=math.pi, stamp=103), 103, True, 1., False, 53)
    assert survey.phase == 'saving'
    assert abs(abs(survey.result['course_deg'])-180) < 1e-6
    assert survey.result['offset_rad'] == pytest.approx(.1, abs=.001)
    assert survey.result['saved'] is False


def test_bad_survey_preserves_previous_offset():
    survey = StraightSurvey()
    survey.start(survey.prepare(0)['token'], geo(), 1)
    for i, x in enumerate([1., 2., 1., 8., 10.]):
        survey.tick(geo(x, stamp=i+2), i+2, False, 1., False, i)
    survey.tick(geo(10., stamp=9), 9, True, 1., False, 9)
    survey.tick(geo(10., stamp=10), 10, True, 1., False, 10)
    assert survey.phase == 'failed' and survey.result is None
    assert survey.old_offset == .1


def test_two_distinct_obstacle_frames_stop_and_duplicate_frames_do_not_count():
    survey = StraightSurvey()
    survey.start(survey.prepare(0)['token'], geo(), 1)
    assert survey.tick(geo(.1, stamp=2), 2, False, 1., True, 1) == .4
    assert survey.tick(geo(.1, stamp=2), 2.1, False, 1., True, 1) == .4
    assert survey.tick(geo(.2, stamp=3), 3, False, 1., True, 2) == 0.
    assert survey.phase == 'failed' and survey.result is None


def test_echo_filter_ignores_isolated_invalid_and_out_of_corridor_returns():
    scan = S(angle_min=-.05, angle_increment=.01, range_min=.5, range_max=8.,
             ranges=[math.inf]*11)
    scan.ranges[5] = 1.
    assert not forward_obstacle(scan, .6)
    scan.ranges[4:7] = [math.nan, .1, -math.inf]
    assert not forward_obstacle(scan, .6)
    scan.ranges[4:7] = [2.5]*3
    assert not forward_obstacle(scan, .6)
    scan.ranges[4:7] = [1.5]*3
    assert forward_obstacle(scan, .6)
    scan.angle_min = math.pi-.05
    assert not forward_obstacle(scan, .6)


def test_coordinate_change_fails_without_motion_or_result():
    survey = StraightSurvey()
    survey.start(survey.prepare(0)['token'], geo(), 1)
    other = geo(.1)
    other['coordinate_reference']['map_id'] = 'another-map'
    assert survey.tick(other, 2, False, 1., False, 2) == 0.
    assert survey.phase == 'failed' and survey.result is None


def test_runtime_confirmation_cancel_and_imu_loss_never_leave_motion_output():
    import ast
    import threading
    import time
    from functools import partial
    from pathlib import Path
    from outdoor_nav.core.tasks import TERMINAL
    from outdoor_nav.core.gait import chassis_prepared
    tree = ast.parse((Path(__file__).parents[1]/'outdoor_nav/runtime.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'OutdoorExecutor')
    names = ('calibration_request', 'calibration_health', 'calibration_tick')
    methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    twist = lambda:S(linear=S(x=0.), angular=S(z=0.))
    scope = dict(math=math, time=time, threading=threading, Twist=twist,
                 TERMINAL=TERMINAL, forward_obstacle=forward_obstacle,
                 chassis_prepared=chassis_prepared, String=lambda **kwargs:S(**kwargs))
    exec(compile(ast.Module(body=methods, type_ignores=[]), '<runtime>', 'exec'), scope)
    outputs=[]
    gaits=[]
    g=geo()
    g.update(estimator_mode='rtk', grade='fixed', imu_stream={'state':'normal'})
    n=S(state_lock=threading.RLock(), heading_survey=StraightSurvey(), owner=None,
        tasks=S(tasks={}), geo=g, stationary_since=time.monotonic()-2,
        config={'stop_hold_s':1., 'footprint_radius_m':.6, 'max_speed_mps':.4,
                'stopped_linear_mps':.1, 'stopped_angular_rps':.06, 'controller_patience_s':60., 'gait_switch_timeout_s':8.},
        status=lambda *_:dict(ready=True, not_ready_reasons=[]),
        chassis={'gait':'flat', 'ready_for_gait_change':True, 'gait_output_enabled':True,
                 'motion_feedback_age_s':0., 'usage_mode_age_s':0., 'ready':False},
        chassis_at=time.monotonic(), gait_pub=S(publish=lambda msg:gaits.append(msg.data)), velocity=(0.,0.),
        scan=S(header=S(stamp=S(sec=1,nanosec=0)), ranges=[math.inf]*11,
               angle_min=-.05, angle_increment=.01, range_min=.5, range_max=8.),
        command_pub=S(publish=lambda cmd:outputs.append((cmd.linear.x,cmd.angular.z))))
    for name in names:
        setattr(n, name, partial(scope[name], n))
    token=n.calibration_request({'action':'prepare'})['token']
    assert not outputs and not n.heading_survey.active
    n.calibration_request({'action':'start','token':token})
    assert not outputs
    n.calibration_tick()
    assert gaits == ['flat'] and outputs[-1] == (0.,0.)
    assert n.heading_survey.phase == 'preparing'
    n.heading_survey.started -= 9
    n.calibration_tick()
    assert n.heading_survey.phase == 'failed' and 'timed out' in n.heading_survey.reason
    assert outputs[-1] == (0.,0.)
    token=n.calibration_request({'action':'prepare', 'distance_m':12})['token']
    n.calibration_request({'action':'start','token':token})
    n.chassis.update(gait='flat', ready=True)
    n.calibration_tick()
    assert n.heading_survey.target == 12
    assert outputs[-1] == (.4,0.)
    n.geo['imu_stream']['state']='interrupted'
    n.calibration_tick()
    assert outputs[-1] == (0.,0.) and n.heading_survey.phase == 'failed'
    n.geo['imu_stream']['state']='normal'
    token=n.calibration_request({'action':'prepare'})['token']
    n.calibration_request({'action':'start','token':token})
    n.calibration_request({'action':'cancel'})
    assert outputs[-1] == (0.,0.) and n.heading_survey.phase == 'canceled'


def test_distance_is_validated_and_bound_to_confirmation():
    survey = StraightSurvey()
    assert survey.prepare(0)['distance_m'] == 10.
    for value in (0, -1, 101, float('nan'), True, '10'):
        with pytest.raises(ValueError):
            survey.prepare(0, value)
    token = survey.prepare(0, 12.)['token']
    survey.start(token, geo(), 1)
    assert survey.snapshot()['target_m'] == 12.
    assert survey.tick(geo(10., stamp=2), 2, False, 1., False, 1) == .4
    assert survey.tick(geo(12., stamp=3), 3, False, 1., False, 2) == 0.
