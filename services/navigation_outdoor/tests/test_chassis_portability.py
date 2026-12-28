"""Hardware-independent task validation and operator control."""
import pytest
from unittest.mock import Mock
from types import SimpleNamespace as S
from outdoor_nav.core.gait import GaitSchedule, chassis_prepared
from outdoor_nav.requests import submit
from outdoor_nav.scene import SceneNavigation
from test_gait import REFERENCE, INTERVALS, request, task_node


@pytest.mark.parametrize('code', [42, 700, None])
def test_route_decision_depends_on_label_not_survey_code(code):
    sections = [{**v, 'gait_code':code} for v in INTERVALS]
    schedule = GaitSchedule(REFERENCE, sections)
    assert schedule.desired(0) == 'flat' and schedule.desired(5) == 'stairs'
    cmd, result = schedule.tick({'x':5., 'y':0.}, 0., 'flat', .1, True, stopped=True)
    assert cmd == 'stairs' and not result['motion_allowed']
    _, result = schedule.tick({'x':5., 'y':0.}, .2, 'stairs', .1, True, stopped=True, motion_ready=False)
    assert not result['confirmed'] and not result['motion_allowed']
    _, result = schedule.tick({'x':5., 'y':0.}, .3, 'stairs', .1, True, stopped=True, motion_ready=True)
    assert result['confirmed'] and result['motion_allowed']


def test_capability_checked_before_acceptance_but_not_on_retries():
    node,_ = task_node()
    node.config['require_chassis_ready'] = True
    node.chassis = {'supported_gaits':['flat'], 'gait_output_enabled':True}
    with pytest.raises(ValueError, match='does not support'):
        submit(node,request())
    assert not node.tasks.tasks
    node.chassis['supported_gaits'].append('stairs')
    task = submit(node,request())
    node.chassis = {}
    assert submit(node,request())['task_id'] == task['task_id']


def test_no_numeric_fallback_or_expired_gait_confirmation():
    body = dict(state=17, usage_mode=1, gait=12290, motion_feedback_age_s=.2, gait_output_enabled=True)
    assert not chassis_prepared(body,.1)
    body['ready_for_gait_change'] = True
    assert not chassis_prepared(body,.9)


def test_operator_checks_before_dispatch():
    chassis = {'fresh':True, 'manual_controls':{'mode':['regular','navigation'], 'gait':['flat']}}
    status = {'chassis':chassis}
    view = SceneNavigation(execution=S(status=lambda:status), execution_enabled=True, chassis_provider_id='mock')
    send = view.chassis.control = Mock(return_value={'ok':True})
    for payload in [{'action':'stand'}, {'action':'mode','value':1}, {'action':'gait','value':'stairs'}]:
        with pytest.raises(ValueError):view.control_chassis(payload)
    payload = {'action':'mode','value':'navigation'}
    for key,value in [('task',{'state':'navigating'}),('heading_calibration',{'active':True}),('error','offline')]:
        status[key]=value
        with pytest.raises(ValueError):view.control_chassis(payload)
        del status[key]
    chassis['fresh']=False
    with pytest.raises(ValueError):view.control_chassis(payload)
    send.assert_not_called()
    chassis['fresh']=True
    assert view.control_chassis(payload)['ok']
    send.assert_called_once_with('mode','navigation')
