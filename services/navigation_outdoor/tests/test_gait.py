from types import SimpleNamespace
import threading

import pytest

from outdoor_nav.core.gait import GaitSchedule, RouteStation, FLAT, STAIRS
from outdoor_nav.core.tasks import TaskStore
from outdoor_nav.requests import submit

REFERENCE = [{"x":0., "y":0.}, {"x":20., "y":0.}]
INTERVALS = [
    {"start_m":0., "end_m":5., "gait":"flat"},
    {"start_m":5., "end_m":10., "gait":"stairs"},
    {"start_m":10., "end_m":20., "gait":"flat"},
]
ORIGIN = {"latitude":30., "longitude":120.}


def tick(schedule, station, now=0., actual=FLAT, age=0., eligible=True, stopped=True):
    return schedule.tick({"x":station, "y":0.}, now, actual, age, eligible, stopped=stopped)


def test_rotation_keeps_the_stairs_gait():
    """The chassis turns in the stairs gait; a rotation must not trade it."""
    schedule = GaitSchedule(REFERENCE, INTERVALS)
    assert tick(schedule, 5., 0.)[0] == STAIRS
    state = tick(schedule, 5., 2., STAIRS)[1]
    assert state["confirmed"] and state["motion_allowed"]
    command, state = tick(schedule, 6., 3., STAIRS)
    assert state["target_gait"] == STAIRS and not state["rotation_hold"]
    assert state["motion_allowed"] or command is not None
    for index in range(4):
        state = tick(schedule, 6., 3. + index, STAIRS)[1]
        assert state["target_gait"] == STAIRS and state["confirmed"]


def test_one_meter_before_and_exact_boundary():
    schedule = GaitSchedule(REFERENCE, INTERVALS)
    assert tick(schedule, 3.99)[1]["target_gait"] == FLAT
    assert tick(schedule, 4.)[0] is None
    tick(schedule, 5., .5, STAIRS)
    assert tick(schedule, 9.5, 1., STAIRS)[1]["confirmed"]
    assert tick(schedule, 10., 2., STAIRS)[0] == FLAT


def test_retry_is_bounded_and_requires_measured_stop_and_real_feedback():
    schedule = GaitSchedule(REFERENCE, INTERVALS)
    command,state=tick(schedule, 5., 0., stopped=False)
    assert command is None and not state['motion_allowed']
    assert tick(schedule, 5., .1)[0] == STAIRS
    assert tick(schedule, 5., .5)[0] is None
    assert tick(schedule, 5., 1.1)[1]["attempts"] == 2
    assert tick(schedule, 5., 2., STAIRS)[1]["motion_allowed"]
    # A later posture command resetting flat must be detected, not a permanent latch.
    assert tick(schedule, 5., 3., FLAT)[0] == STAIRS
    assert not tick(schedule, 5., 4., STAIRS, age=2.)[1]["motion_allowed"]
    command,state=tick(schedule,5.,13.)
    assert command is None and state['failed'] and not state['motion_allowed']
    assert state['reason']=='gait_switch_timeout'


def test_unsafe_state_does_not_publish_and_unknown_is_not_guessed():
    schedule = GaitSchedule(REFERENCE, INTERVALS)
    assert tick(schedule, 5., eligible=False)[0] is None
    assert tick(schedule, 5., eligible=False)[1]["reason"] == "waiting_for_eligible_state"
    unknown = GaitSchedule(REFERENCE, [{"start_m":0., "end_m":20., "gait":"unknown", "gait_code":None}])
    assert tick(unknown, 5.)[0] is None
    assert tick(unknown, 5.)[1]["target_gait"] is None
    assert tick(GaitSchedule(REFERENCE, []), 0.)[0] is None


def test_reverse_route_and_start_inside_stairs():
    reverse = GaitSchedule(list(reversed(REFERENCE)), INTERVALS)
    assert reverse.tick({"x":15., "y":0.},0.,FLAT,0.,True,stopped=True)[0] == STAIRS
    inside = GaitSchedule(REFERENCE, [{"start_m":0., "end_m":3., "gait":"stairs"},
                                     {"start_m":3., "end_m":20., "gait":"flat"}])
    assert tick(inside,0.)[0] == STAIRS
    assert tick(inside,3.,.5,STAIRS)[0] == FLAT


def test_nearby_stairs_stay_separate_and_parallel_road_does_not_skip_progress():
    intervals = [
        {"start_m":0., "end_m":2., "gait":"flat"},
        {"start_m":2., "end_m":4., "gait":"stairs"},
        {"start_m":4., "end_m":5., "gait":"flat"},
        {"start_m":5., "end_m":7., "gait":"stairs"},
        {"start_m":7., "end_m":20., "gait":"flat"},
    ]
    schedule = GaitSchedule(REFERENCE, intervals)
    assert schedule.gaits == [FLAT, STAIRS, FLAT, STAIRS, FLAT]
    assert tick(schedule,4.5,actual=STAIRS)[1]["target_gait"] == FLAT
    route = RouteStation([{"x":0.,"y":0.},{"x":20.,"y":0.},{"x":20.,"y":1.},{"x":0.,"y":1.}])
    assert route.update({"x":5.,"y":1.}) == 5.
    assert route.update({"x":4.,"y":0.}) == 4.


def test_rounded_corner_advances_without_skipping_to_a_distant_parallel_road():
    route = RouteStation([{"x": 0., "y": 0.}, {"x": 3., "y": 0.},
                          {"x": 3., "y": 2.}, {"x": 6., "y": 2.}])
    route.update({"x": 2.8, "y": 0.})
    assert route.update({"x": 2.85, "y": 0.4}) == pytest.approx(2.85)
    route.update({"x": 3., "y": 1.8})
    assert route.update({"x": 3.4, "y": 1.85}) == pytest.approx(4.85)
    assert route.update({"x": 5., "y": 2.}) == pytest.approx(7.)


def test_sensor_approach_is_validated_and_stairs_shift_with_its_length():
    node,_=task_node()
    reference=[{'x':-3.,'y':0.},{'x':0.,'y':0.},{'x':0.,'y':5.},{'x':0.,'y':8.}]
    payload={**request(),'reference_path':reference,'goal':reference[-1], 'intervals':[
        {'start_m':0.,'end_m':3.,'gait':'flat','grade':'unknown',
         'source_kind':'sensor_approach','sources':[],'requires_sensor_validation':True},
        {'start_m':3.,'end_m':8.,'gait':'flat'},
        {'start_m':8.,'end_m':11.,'gait':'stairs'}]}
    task=submit(node,payload)
    assert task['intervals'][0]['source_kind']=='sensor_approach'
    schedule=GaitSchedule(task['reference_path'],task['intervals'])
    assert schedule.desired(7.) == FLAT and schedule.desired(8.) == STAIRS
    assert schedule.tick({'x':-3.,'y':0.},0.,FLAT,0.,True,stopped=True)[1]['target_gait']==FLAT


def task_node():
    status = {"ready":True, "localization_grade":"float", "coordinate_reference":{
        "frame_id":"map", "axes":"east_north", "origin_wgs84":ORIGIN,
        "map_offset_xy_m":[0.,0.], "antenna_xy_m":[0.,0.], "reference_point":"base_link"}}
    node = SimpleNamespace(tasks=TaskStore(),state_lock=threading.RLock(),
        config={"fixed_arrival_m":3.,"float_arrival_m":3.},
        runtime={"gait_switching_enabled":True},status=lambda *_:status)
    return node,status


def request():
    return {"frame_id":"map", "reference_path":REFERENCE, "goal":REFERENCE[-1],
        "request_id":"c"*32, "map_id":"field-v1", "version":"a"*16,
        "origin_wgs84":ORIGIN, "intervals":INTERVALS}


def test_route_metadata_is_owned_and_retry_cannot_replace_it():
    node,status = task_node();p=request();task=submit(node,p)
    assert task["intervals"] == INTERVALS and task["map_version"] == "a"*16
    status["ready"]=False
    assert submit(node,p)["task_id"] == task["task_id"]
    with pytest.raises(ValueError):submit(node,{**p,"version":"b"*16})


def test_wrong_origin_and_unconfigured_gait_reject_before_task_replacement():
    node,status = task_node()
    with pytest.raises(ValueError):submit(node,{**request(),"origin_wgs84":{"latitude":0.,"longitude":0.}})
    node.runtime["gait_switching_enabled"]=False
    with pytest.raises(ValueError):submit(node,request())
    assert not node.tasks.tasks


def test_worker_stops_until_actual_feedback_and_controller_match(monkeypatch):
    from outdoor_nav.runtime import OutdoorExecutor
    import outdoor_nav.runtime as runtime
    node, status = task_node()
    node.log_gait = lambda *args: OutdoorExecutor.log_gait(node, *args)
    task = submit(node, request())
    node.tasks.update(task["task_id"], state="navigating")
    node.owner = task["task_id"]
    node.gait_schedule = node.gait_task = None
    sent = []
    node.gait_pub = SimpleNamespace(publish=lambda msg: sent.append(msg.data))
    from outdoor_nav.core.guidance import RouteGuidance, gait_boundary_points
    node.route_guidance = RouteGuidance(REFERENCE, REFERENCE[0], REFERENCE[-1],
                                        checkpoints=gait_boundary_points(REFERENCE, INTERVALS))
    node.pose = lambda: {"x":5., "y":0., "age_s":.01}
    node.config["sensor_timeout_s"] = 1.
    node.config.update(stop_hold_s=1.,gait_switch_timeout_s=10.)
    node.stationary_since=99.
    node.velocity_at=100.
    velocities=[]
    node.command_pub=SimpleNamespace(publish=lambda msg:velocities.append(msg.linear.x))
    node.stopping = False
    node.raw_received = 100.
    node.raw_command = SimpleNamespace(linear=SimpleNamespace(x=0.), angular=SimpleNamespace(z=0.))
    node.chassis = {"ready":True,"gait":FLAT,"ready_for_gait_change":True,"motion_feedback_age_s":.01,
                    "supported_gaits":[FLAT,STAIRS],"gait_output_enabled":True}
    node.chassis_at = 100.
    node.status = lambda *_: {"health":{"chassis":True,"localization":True,"motion_enabled":True}}
    monkeypatch.setattr(runtime.time,"monotonic",lambda:100.1)
    OutdoorExecutor.gait_tick(node)
    assert not sent
    node.route_guidance.begin_alignment(node.route_guidance.pending_boundary())
    OutdoorExecutor.gait_tick(node)
    assert not sent
    node.route_guidance.complete_boundary(node.route_guidance.pending_boundary())
    OutdoorExecutor.gait_tick(node)
    assert sent == [STAIRS] and velocities==[0.]
    assert not node.tasks.snapshot()["gait_status"]["confirmed"]
    node.controller_id=lambda:'StairsFollowPath'
    assert not OutdoorExecutor.motion_allowed(node,node.tasks.snapshot())
    node.chassis['gait']=STAIRS
    OutdoorExecutor.gait_tick(node)
    node.active_controller='FollowPath'
    assert not OutdoorExecutor.motion_allowed(node,node.tasks.snapshot())
    node.active_controller='StairsFollowPath'
    assert OutdoorExecutor.motion_allowed(node,node.tasks.snapshot())
    node.align_override = SimpleNamespace()
    assert not OutdoorExecutor.motion_allowed(node,node.tasks.snapshot())
    node.tasks.cancel(task["task_id"])
    OutdoorExecutor.gait_tick(node)
    assert sent == [STAIRS] and node.gait_schedule is None


def test_prepare_and_confirmation_have_separate_deadlines():
    schedule = GaitSchedule(REFERENCE, INTERVALS)
    assert tick(schedule, 5., 0., stopped=False)[0] is None
    assert not tick(schedule, 5., 8., stopped=False)[1]['failed']
    assert tick(schedule, 5., 9.)[0] == STAIRS
    assert not tick(schedule, 5., 13.)[1]['failed']
    assert tick(schedule, 5., 14.)[1]['reason'] == 'gait_switch_timeout'
    waiting = GaitSchedule(REFERENCE, INTERVALS)
    tick(waiting, 5., 0., eligible=False)
    assert tick(waiting, 5., 15., eligible=False)[1]['reason'] == 'gait_prepare_timeout'
