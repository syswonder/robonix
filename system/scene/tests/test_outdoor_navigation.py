# SPDX-License-Identifier: MulanPSL-2.0
"""The outdoor consumer accepts providers without vendor-specific packages."""
import json
from types import SimpleNamespace as S
from unittest.mock import Mock

import pytest

from scene_service import outdoor_navigation as nav


MAP = dict(map_id='trail',version='b'*16,origin_wgs84=dict(latitude=30.,longitude=120.))
ROUTE = dict(**MAP, frame_id='map', reference_path=[{'x':0.,'y':0.},{'x':3.,'y':0.}], goal={'x':3.,'y':0.})


def state():
    return dict(ready=True, localization_grade='fixed', coordinate_reference=dict(
        **MAP, frame_id='map', axes='east_north', map_offset_xy_m=[0.,0.],
        reference_point='base_link', antenna_xy_m=[0.,0.]))


def test_retry_reuses_the_accepted_route_and_rejects_a_different_goal(tmp_path):
    execution = Mock()
    execution.status.return_value = state()
    execution.follow_reference.side_effect = [TimeoutError(), 'c'*32]
    client = nav.SceneNavigation(tmp_path, execution, execution_enabled=True)
    client.bind_map(MAP)
    with pytest.raises(TimeoutError):
        client.submit_reference(ROUTE, 'c'*32, {'place':'A'})
    original = execution.follow_reference.call_args.args[0]
    result = client.submit_reference({**ROUTE, 'reference_path':[]}, 'c'*32, {'place':'A'})
    assert result['accepted'] and execution.follow_reference.call_args.args[0] == original
    with pytest.raises(ValueError,match='different goal'):
        client.submit_reference(ROUTE, 'c'*32, {'place':'B'})
    assert execution.follow_reference.call_count == 2


def test_readonly_profile_and_wrong_reference_block_dispatch(tmp_path):
    execution = Mock()
    execution.status.return_value = state()
    client = nav.SceneNavigation(tmp_path, execution)
    client.bind_map(MAP)
    assert not client.status()['ready']
    with pytest.raises(ValueError):client.submit_reference(ROUTE,'b'*32,{})
    client.execution_enabled = True
    execution.status.return_value['coordinate_reference']['version'] = 'different'
    with pytest.raises(ValueError):client.submit_reference(ROUTE,'c'*32,{})
    execution.follow_reference.assert_not_called()


def test_only_discovered_supported_controls_are_available(monkeypatch, tmp_path):
    status = dict(state(), chassis=dict(fresh=True, manual_controls={'posture':['stand'], 'gait':['stairs']}),
                  heading_calibration={'active':False})
    client = nav.SceneNavigation(tmp_path, S(status=lambda:status), execution_enabled=True,
                                 chassis_provider_id='other', provider_id='different-navigation')
    monkeypatch.setattr(nav,'_available',lambda who, cap: (who, cap)==('other','robonix/primitive/quadruped/posture'))
    invoke = Mock(return_value=S(success=True,message='confirmed'))
    monkeypatch.setattr(nav,'_call',invoke)
    assert client.status()['chassis']['manual_controls']=={'posture':['stand']}
    assert client.status()['heading_calibration_available'] is False
    with pytest.raises(ValueError):client.control_chassis({'action':'gait','value':'stairs'})
    with pytest.raises(ValueError):client.calibrate_heading({'action':'prepare'})
    status['task']={'state':'navigating'}
    with pytest.raises(ValueError):client.control_chassis({'action':'stand'})
    invoke.assert_not_called()
    status['task']=None
    assert client.control_chassis({'action':'stand'})['ok']
    invoke.assert_called_once_with('other','robonix/primitive/quadruped/posture',{'posture_name':'stand'},11)
    status['chassis']['fresh']=False
    assert not client.status()['chassis']['manual_controls']


def test_snapshot_and_calibration_use_selected_contracts(monkeypatch, tmp_path):
    client = nav.SceneNavigation(tmp_path, provider_id='alternative', execution_enabled=True)
    monkeypatch.setattr(nav,'_available',lambda *_:True)
    call=Mock(return_value=S(ok=True,result_json='{"ok":true}'))
    monkeypatch.setattr(nav,'_call',call)
    assert client.costmap('local')['ok']
    call.assert_called_with('alternative',nav.NAV+'snapshot',{'layer':'local'},2)
    assert client.clouds()['ok']
    call.assert_called_with('alternative',nav.NAV+'snapshot',{'layer':'cloud'},2)
    assert client.calibrate_heading({'action':'prepare'})['ok']
    assert json.loads(call.call_args.args[2]['request_json'])=={'action':'prepare'}
    call.return_value=S(ok=False,detail='unavailable')
    with pytest.raises(ValueError,match='unavailable'):client.costmap('global')
