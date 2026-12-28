"""Real NavFn, synthetic maps, localhost domain 197; no controller or chassis."""
import asyncio
import json
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time
from types import SimpleNamespace as S

os.environ.update(ROS_DOMAIN_ID='197', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from tf2_ros import StaticTransformBroadcaster
import yaml

from outdoor_nav.core.guidance import RouteGuidance
from outdoor_nav.executor import Executor


def p(x,y=0.): return {'x':float(x),'y':float(y)}


def wait(check, seconds=12):
    deadline=time.monotonic()+seconds
    while time.monotonic()<deadline:
        result=check()
        if result:return result
        time.sleep(.02)
    raise TimeoutError('Isolated NavFn test timed out')


rclpy.init()
node=rclpy.create_node('rolling_goal_probe')
for _ in range(15):rclpy.spin_once(node,timeout_sec=.05)
assert all(name=='rolling_goal_probe' for name in node.get_node_names()), 'Domain 197 is already occupied'
folder=Path(tempfile.mkdtemp(prefix='rolling-navfn-'))
params={
 'planner_server':{'ros__parameters':{'use_sim_time':False,'planner_plugins':['GridBased'],
    'GridBased':{'plugin':'nav2_navfn_planner/NavfnPlanner','tolerance':.6,'allow_unknown':True}}},
 'global_costmap':{'global_costmap':{'ros__parameters':{
    'global_frame':'map','robot_base_frame':'base_link','use_sim_time':False,'robot_radius':.5,
    'resolution':.1,'width':20,'height':20,'origin_x':-10.,'origin_y':-10.,'rolling_window':False,
    'track_unknown_space':True,'update_frequency':5.,'publish_frequency':5.,'always_send_full_costmap':True,
    'plugins':['static_layer','inflation_layer'],
    'static_layer':{'plugin':'nav2_costmap_2d::StaticLayer','map_subscribe_transient_local':True,'map_topic':'/map'},
    'inflation_layer':{'plugin':'nav2_costmap_2d::InflationLayer','inflation_radius':.8,'cost_scaling_factor':3.}}}}}
(folder/'params.yaml').write_text(yaml.safe_dump(params))
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
pub=node.create_publisher(OccupancyGrid,'/map',qos)
state=S(global_map=None,hardware=True,config={'footprint_radius_m':.5,'planner_tolerance_m':.6},
        get_clock=node.get_clock)
sub=node.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m:setattr(state,'global_map',m),qos)
tf=StaticTransformBroadcaster(node)
tr=TransformStamped();tr.header.frame_id='map';tr.child_frame_id='base_link';tr.transform.rotation.w=1.
tr.header.stamp=node.get_clock().now().to_msg();tf.sendTransform(tr)
msg=OccupancyGrid();msg.header.frame_id='map';msg.info.width=msg.info.height=200;msg.info.resolution=.1
msg.info.origin.position.x=msg.info.origin.position.y=-10.;msg.info.origin.orientation.w=1.
msg.data=[0]*40000
for row in range(90,110):
    for col in range(120,130):msg.data[row*200+col]=100
msg.header.stamp=node.get_clock().now().to_msg();pub.publish(msg)
executor=SingleThreadedExecutor();executor.add_node(node)
thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
log=(folder/'planner.log').open('w')
process=subprocess.Popen(['/opt/ros/humble/lib/nav2_planner/planner_server','--ros-args','--params-file',str(folder/'params.yaml')],stdout=log,stderr=subprocess.STDOUT)
try:
    client=node.create_client(ChangeState,'/planner_server/change_state')
    assert client.wait_for_service(timeout_sec=12)
    for transition in (1,3):
        req=ChangeState.Request();req.transition.id=transition
        future=client.call_async(req);wait(future.done);assert future.result().success
    wait(lambda:state.global_map is not None)
    state.path_client=ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
    assert state.path_client.wait_for_server(timeout_sec=8)
    async def result(future,task):
        wait(future.done)
        return future.result()
    state.result=result
    reports=[]
    for title,points in [('straight_remote',[p(0),p(80)]),('corner',[p(0),p(4),p(4,4)])]:
        g=RouteGuidance(points,points[0],points[-1])
        window=g.window(points[0],sparse=True)
        path=asyncio.run(Executor.plan_guided_window(state,g,window,points[0],'isolated'))
        assert path is not None,state.planner_failure
        xy=[(v.pose.position.x,v.pose.position.y) for v in path.poses]
        assert max(abs(y) for x,y in xy)>1., 'No obstacle detour'
        if title=='corner':assert max(x for x,y in xy)<=4.25
        reports.append({'case':title,'poses':len(xy),'endpoint':xy[-1],'max_lateral':max(abs(y) for x,y in xy)})
    # The closest edge is unreachable behind this complete wall; choose the
    # reachable near side rather than issuing a path across occupied cells.
    for row in range(200):msg.data[row*200+150]=100
    old=state.global_map.header.stamp
    msg.header.stamp=node.get_clock().now().to_msg();pub.publish(msg)
    wait(lambda:state.global_map.header.stamp!=old and state.global_map.data[100*200+150]>=99)
    g=RouteGuidance([],p(0),p(80))
    path=asyncio.run(Executor.plan_guided_window(state,g,g.window(p(0),sparse=True),p(0),'isolated'))
    assert path is not None,state.planner_failure
    assert path.poses[-1].pose.position.x<4.6
    reports.append({'case':'unreachable_far_edge','endpoint_x':path.poses[-1].pose.position.x})
    assert node.count_publishers('/cmd_vel')==0 and node.count_publishers('/NAV_CMD')==0
    (folder/'result.json').write_text(json.dumps({'passed':True,'motion_publishers':0,'cases':reports},indent=2))
    print((folder/'result.json').read_text());print('evidence',folder)
finally:
    process.terminate()
    try:process.wait(timeout=6)
    except subprocess.TimeoutExpired:process.kill();process.wait(timeout=3)
    log.close();executor.shutdown(timeout_sec=3);node.destroy_node();rclpy.shutdown();thread.join(timeout=3)
