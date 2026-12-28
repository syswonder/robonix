from types import SimpleNamespace as S
from unittest.mock import Mock
import pytest
from lynx_chassis import main
from lynx_chassis.chassis_status import semantic_status


@pytest.mark.parametrize('raw,label,ready',[(0x1001,'flat',False),(0x1003,'stairs',False),
                                          (0x3002,'flat',True),(0x3003,'stairs',True),(42,'unknown',False)])
def test_survey_is_not_motion_authorization(raw,label,ready):
    state = semantic_status(17,raw,.1,1,.2,True,True,True)
    assert state['gait'] == label and state['ready'] == ready
    assert state['ready_for_gait_change'] and state['diagnostics']['raw_gait']==raw
    stale = semantic_status(17,raw,2.,1,.2,True,True,True)
    assert not stale['ready_for_gait_change'] and stale['gait']=='unknown'
    unarmed = semantic_status(17,raw,.1,1,.2,False,False,False)
    assert not unarmed['ready'] and not any(unarmed['manual_controls'].values())


def test_operator_rejects_unarmed_unknown_and_unconfirmed(monkeypatch):
    run = Mock(return_value=S(returncode=1))
    monkeypatch.setattr(main.subprocess,'run',run)
    monkeypatch.setattr(main,'settings',None)
    assert not main.operator_request('mode','navigation',S).confirmed
    monkeypatch.setattr(main,'settings',{'env':{'LYNX_ALLOW_MANUAL':'1','LYNX_ALLOW_GAIT':'0'}})
    monkeypatch.setattr(main,'processes',[S(poll=lambda:None)]*2)
    monkeypatch.setattr(main,'stopping',S(is_set=lambda:False))
    for a,v in [('mode','1'),('posture','--apply'),('gait','stairs')]:
        assert not main.operator_request(a,v,S).confirmed
    run.assert_not_called()
    assert not main.operator_request('mode','navigation',S).confirmed
    assert run.call_args.args[0][3:5]==['--mode','1']
    run.return_value.returncode=0
    assert main.operator_request('posture','stand',S).confirmed


def test_aggregated_faults_use_portable_categories_and_retain_vendor_diagnostics():
    from lynx_chassis.chassis_status import fault_snapshot
    event = S(severities=[3,4], resources=['joint_9','joint_10'], code=0x8014, name='joint_position_over_limit')
    msg = S(active_faults=[event], timestamp=S(sec=12,nanosec=500000000))
    result = fault_snapshot(msg)
    assert result['stamp_s']==12.5
    assert result['faults'][0]['category']=='joint_position_limit'
    assert result['faults'][0]['severity']=='error'
    assert result['faults'][0]['resources']==event.resources
    event.code=0xABCD
    assert fault_snapshot(msg)['faults'][0]['category']=='vendor_fault'
    msg.active_faults=[]
    assert fault_snapshot(msg)['faults']==[]


def test_generated_operator_wire_uses_feedback_not_request_acceptance(monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    import grpc
    import chassis_pb2 as pb
    import quadruped_pb2 as quad
    import robonix_contracts_pb2_grpc as rpc
    from robonix_api.lifecycle import resolve_servicer, bind_user_handler
    run = Mock(return_value=S(returncode=0))
    monkeypatch.setattr(main.subprocess, 'run', run)
    monkeypatch.setattr(main, 'settings', {'env':{'LYNX_ALLOW_MANUAL':'1','LYNX_ALLOW_GAIT':'1'}})
    monkeypatch.setattr(main, 'processes', [S(poll=lambda:None)]*2)
    monkeypatch.setattr(main, 'stopping', S(is_set=lambda:False))
    server = grpc.server(ThreadPoolExecutor(max_workers=2))
    for contract, handler, _ in main.chassis._grpc_handlers:
        cls, method, add, _ = resolve_servicer(contract, rpc)
        add(bind_user_handler(cls,method,handler)(),server)
    port = server.add_insecure_port('127.0.0.1:0')
    server.start()
    try:
        with grpc.insecure_channel(f'127.0.0.1:{port}') as ch:
            assert rpc.RobonixPrimitiveChassisSetModeStub(ch).SetMode(pb.SetMode_Request(value='navigation'), timeout=2).confirmed
            assert rpc.RobonixPrimitiveChassisSetGaitStub(ch).SetGait(pb.SetGait_Request(value='flat'), timeout=2).confirmed
            run.return_value.returncode=1
            assert not rpc.RobonixPrimitiveQuadrupedPostureStub(ch).SetPosture(quad.SetPosture_Request(posture_name='stand'),timeout=2).success
            assert run.call_count==3
    finally:
        server.stop(0).wait()


def test_status_waits_for_complete_feedback_after_ack(monkeypatch):
    from unittest.mock import MagicMock
    from lynx_chassis import monitor_protocol, prepare
    socket = MagicMock()
    monkeypatch.setattr(monitor_protocol.socket, 'socket', lambda *args: socket)
    feedback = dict(MotionState=17, Gait=12290, ControlUsageMode=1)
    channel = socket.__enter__.return_value
    channel.recv.side_effect = [monitor_protocol.frame({'PatrolDevice': {'Items': items}}) for items in (
        {'ErrorCode': 0}, {'MotionStatus': {}}, {'BasicStatus': {'Gait': 4097}},
        {'BasicStatus': feedback})]
    assert prepare.status() == feedback
    channel.send.assert_called_once()


def test_command_ignores_telemetry_and_unrelated_ack(monkeypatch):
    from lynx_chassis import prepare
    ack = dict(Type=0x00100001, Command=0x00300002, Items={'ErrorCode': 0})
    packets = [{'Items': {'BasicStatus': {}}}, dict(ack, Command=5), ack]
    monkeypatch.setattr(prepare, 'replies', lambda *args: iter(packets))
    assert prepare.send('gait', {'GaitParam': 12290}) == ack


def test_status_error_is_not_confirmation(monkeypatch):
    from lynx_chassis import monitor_protocol, prepare
    packets = [{'Items': {'ErrorCode': 1}}]
    monkeypatch.setattr(monitor_protocol, 'replies', lambda *args: iter(packets))
    assert prepare.status() == {}
