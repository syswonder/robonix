# SPDX-License-Identifier: MulanPSL-2.0
"""No robot or ROS traffic: feed the standard String payload to the survey."""
import json
from unittest.mock import Mock

import pytest

from outdoor_mapping.core import Mapping
from outdoor_mapping.locomotion import CHASSIS_STATUS, chassis_feedback, profile
from outdoor_mapping.measured import plan
from outdoor_mapping.ros_input import Inputs
from test_core import finish
from test_measured import road


def status(gait='flat', age=.1, supported=('flat', 'stairs')):
    return chassis_feedback(json.dumps(dict(gait=gait, motion_feedback_age_s=age,
                                             ready=False, supported_gaits=supported)))


def test_semantic_status_discovery_is_not_a_raw_ros_subscription():
    inputs = Inputs(None, None, {'gait': {'contract': CHASSIS_STATUS, 'provider_id': 'test_base'}})
    inputs.endpoint = Mock(return_value='/feedback')
    config, topic = inputs.gait_binding()
    inputs.endpoint.assert_called_once_with(CHASSIS_STATUS, 'test_base')
    assert topic == '/feedback' and config['msg_type'] == 'std_msgs/msg/String'
    inputs.config['gait']['field'] = 'vendor.gait'
    with pytest.raises(ValueError, match='raw gait'):
        inputs.gait_binding()


@pytest.mark.parametrize('raw', ['[]', '{}', 'invalid', '{"gait":12290}',
    '{"gait":"flat","motion_feedback_age_s":-1,"supported_gaits":["flat"]}',
    '{"gait":"flat","motion_feedback_age_s":true,"supported_gaits":["flat"]}'])
def test_bad_status_never_becomes_a_flat_road(raw):
    with pytest.raises(ValueError):
        chassis_feedback(raw)


def test_manual_survey_keeps_semantic_boundaries_without_codes(tmp_path, monkeypatch):
    clock = [100.]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    m = Mapping(tmp_path, {'gait_source': 'semantic'})
    def feed(i, label):
        clock[0] += 1
        m.observe('rtk_status', dict(receiver_quality=4, fix_age_s=0., measurement_age_s=0.), 'status')
        m.observe('gait', status(label), 'chassis')
        m.observe('fix', dict(latitude=30., longitude=120.+i*.00001), 'fix')
    feed(0, 'flat')
    assert m.status()['gait'] == 'flat'
    m.capture({'action':'start'})
    for i in range(1, 15):
        feed(i, 'stairs' if 4 <= i < 10 else 'flat')
    saved = finish(m, 'semantic')
    roads = saved['network']['roads']
    assert saved['gait_code_map'] == {} and saved['gait_source'] == 'semantic'
    assert [r['gait'] for r in roads] == ['flat', 'stairs', 'flat']
    assert all(r['gait_code'] is None and r['required_gait'] == r['gait'] for r in roads)
    events = saved['report']['gait_events']
    assert [e['gait'] for e in events] == ['flat', 'stairs', 'flat']
    payload = dict(map_id=saved['map_id'], version=saved['version'],
                   start=roads[0]['points'][0], goal=roads[-1]['points'][-1])
    route = m.plan_route(payload)
    assert [i['gait'] for i in route['intervals']] == ['flat', 'stairs', 'flat']
    assert all('gait_code' not in i for i in route['intervals'])
    m.observe('gait', status(supported=['flat']), 'chassis')
    with pytest.raises(ValueError, match='disconnected'):
        m.plan_route(payload)
    m.observe('gait', status(age=1.6), 'chassis')
    clock[0] += .5
    assert m.status()['gait'] == 'unknown' and not m.status()['ready']
    with pytest.raises(ValueError, match='Fresh chassis'):
        m.plan_route(payload)
    m.close()


def test_legacy_map_uses_survey_table_not_current_chassis(tmp_path):
    m = Mapping(tmp_path, {'gait_source':'semantic'})
    edge = road('a','a','b',(0,0),(5,0))
    edge['gait_code'] = 42
    m.current = dict(network=dict(nodes=[], roads=[edge]), gait_code_map={'42':'flat'},
                     map_id='old', version='v1', origin_wgs84={'latitude':30.,'longitude':120.})
    m.observe('gait', status(), 'chassis')
    payload = dict(map_id='old', version='v1', start=edge['points'][0], goal=edge['points'][-1])
    result = m.plan_route(payload)
    assert result['intervals'][0]['gait'] == 'flat' and 'gait_code' not in result['intervals'][0]
    assert edge['gait_code'] == 42
    with pytest.raises(ValueError, match='Incompatible'):
        m.capture({'action': 'start'})
    m.current['gait_code_map'] = {'42':'stairs'}
    with pytest.raises(ValueError, match='disagrees'):
        m.plan_route(payload)


@pytest.mark.parametrize('incompatible', ['stairs','unknown'])
def test_wheels_use_flat_detour_and_never_relabel_stairs(incompatible):
    direct = road('ab','a','b',(0,0),(10,0),incompatible)
    if incompatible == 'unknown': direct['gait_code'] = 999
    roads = [direct, road('ac','a','c',(0,0),(0,3)),
             road('cd','c','d',(0,3),(10,3)), road('db','d','b',(10,3),(10,0))]
    value = dict(network=dict(nodes=[], roads=roads))
    a,b = direct['points']
    route = plan(value,a,b,[],body=profile('wheeled'))
    assert route['road_ids'] == ['ac','cd','db'] and route['length_m'] == 16.
    assert not route['intervals'] and not route['gait_annotations_available']
    assert route['blocked_road_ids'] == ['ab']
    with pytest.raises(ValueError,match='disconnected'):
        plan(value,a,b,['cd'],body=profile('wheeled'))
    assert direct['gait'] == incompatible
    if incompatible == 'stairs':
        assert plan(value,a,b,[],body=profile('legged', {'7':'stairs','8':'flat'}))['length_m'] == 10.


def test_cannot_skip_stair_road_by_approach_or_snapping_to_other_flat_road():
    roads = [road('s','a','b',(0,0),(0,6),'stairs'), road('f','b','c',(0,6),(0,20))]
    value = dict(network=dict(nodes=[], roads=roads))
    goal = roads[-1]['points'][-1]
    for start in (dict(x=-4.,y=3.), dict(x=0.,y=5.9)):
        with pytest.raises(ValueError,match='unsupported'):
            plan(value,start,goal,[],body=profile('wheeled'))
    with pytest.raises(ValueError, match='closed'):
        plan(value,goal,dict(x=0.,y=3.),[],body=profile('wheeled'))


def test_blocked_start_connector_cannot_cross_closed_road():
    from outdoor_mapping.measured import _check_connector
    roads=[road('s','a','b',(0,0),(0,6),'stairs')]
    with pytest.raises(ValueError,match='crosses'):
        _check_connector(dict(x=-2., y=3.),dict(x=2.,y=3.),roads,{'s'})
    with pytest.raises(ValueError,match='overlaps'):
        _check_connector(dict(x=0., y=-3.),dict(x=0.,y=7.),roads,{'s'})
