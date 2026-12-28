"""Local Atlas + ROS 2 mock primitives. No native chassis, velocity or hardware I/O."""
import json
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time

import grpc


def run():
    os.environ.update(ROS_DOMAIN_ID='198', ROS_LOCALHOST_ONLY='1', ROBONIX_PROVIDER_BIND_HOST='127.0.0.1')
    with socket.socket() as probe:
        probe.bind(('127.0.0.1',0))
        endpoint = '127.0.0.1:' + str(probe.getsockname()[1])
    os.environ['ROBONIX_ATLAS'] = endpoint
    with tempfile.TemporaryDirectory() as wd:
        atlas = subprocess.Popen(['robonix-atlas','--listen',endpoint,'--capabilities',
                                   str(Path(os.environ['ROBONIX_SOURCE_PATH'])/'capabilities')],cwd=wd)
        try:
            with grpc.insecure_channel(endpoint) as channel:
                grpc.channel_ready_future(channel).result(timeout=5)
            assert atlas.poll() is None
            exercise(wd)
        finally:
            atlas.terminate()
            atlas.wait(timeout=6)


def exercise(wd):
    import rclpy
    from std_msgs.msg import String
    from robonix_api import ATLAS, Primitive, Service
    from outdoor_nav import atlas_bridge
    from outdoor_nav.core.gait import GaitSchedule
    from outdoor_nav.scene import AtlasChassis
    from outdoor_mapping.ros_input import Inputs
    from outdoor_mapping.locomotion import CHASSIS_STATUS, chassis_feedback
    from outdoor_mapping.core import Mapping
    from chassis_pb2 import SetMode_Response
    from concurrent.futures import ThreadPoolExecutor
    import robonix_contracts_pb2_grpc as rpc

    rclpy.init()
    node = rclpy.create_node('semantic_status_test')
    assert node.get_namespace() == '/'
    server = grpc.server(ThreadPoolExecutor(max_workers=2))
    class Operator(rpc.RobonixPrimitiveChassisSetModeServicer):
        def SetMode(self, req, context):
            return SetMode_Response(confirmed=req.value == 'navigation', detail=req.value)
    rpc.add_RobonixPrimitiveChassisSetModeServicer_to_server(Operator(),server)
    ports = {name:server.add_insecure_port('127.0.0.1:0') for name in ('base_a','base_b')}
    server.start()
    mapping = Service(id='mock_mapping',namespace='robonix/service')
    ATLAS.register_service(mapping.id,mapping.namespace)
    ATLAS.register_service(atlas_bridge.service.id,atlas_bridge.service.namespace)
    ATLAS.register_service('outdoor_scene','robonix/system/scene')
    try:
        for name, codes in [('base_a',{'flat':42,'stairs':43}),('base_b',{'flat':700,'stairs':800})]:
            body = Primitive(id=name,namespace='robonix/primitive/chassis')
            ATLAS.register_primitive(name,body.namespace)
            body.declare_ros2_topic(CHASSIS_STATUS, '/mock/'+name+'/feedback',qos='reliable')
            body.declare_ros2_topic('robonix/primitive/chassis/gait_in','/mock/'+name+'/request',qos='reliable')
            ATLAS.declare_capability(name,'robonix/primitive/chassis/set_mode','grpc',f'127.0.0.1:{ports[name]}')
            assert AtlasChassis(name).control('mode','navigation')['ok']
            assert not AtlasChassis(name).control('mode','regular')['ok']
            cfg,err = atlas_bridge.resolve({'provider_ids':{'chassis':name},'gait_switching_enabled':True,
                'topic_remap':{'cloud':'/mock/cloud','odom':'/mock/odom','localization':'/mock/status'}})
            assert not err,err
            m = Mapping(Path(wd)/name,{'gait_source':'semantic'})
            inputs = Inputs(mapping,m,{'gait':{'provider_id':name,'contract':CHASSIS_STATUS}})
            _,topic = inputs.gait_binding()
            assert cfg['topic_remap']['chassis'] == topic == '/mock/'+name+'/feedback'
            assert cfg['gait_output_topic'] == '/mock/'+name+'/request'
            state = {'raw':codes['flat']}
            signals = []
            def change(msg):
                signals.append(msg.data)
                state['raw'] = codes[msg.data]
            def observe(msg):
                m.observe('gait',chassis_feedback(msg.data),topic)
            feedback = node.create_publisher(String,topic,10)
            request = node.create_publisher(String,cfg['gait_output_topic'],10)
            a = node.create_subscription(String,topic,observe,10)
            b = node.create_subscription(String,cfg['gait_output_topic'],change,10)
            schedule = GaitSchedule([dict(x=0.,y=0.),dict(x=6.,y=0.)],
                [dict(start_m=0.,end_m=6.,gait='stairs')])
            finish = time.monotonic()+5
            while time.monotonic()<finish:
                label = next(k for k,v in codes.items() if v==state['raw'])
                feedback.publish(String(data=json.dumps({'gait':label,'motion_feedback_age_s':.01,
                    'supported_gaits':list(codes),'ready':True})))
                rclpy.spin_once(node,timeout_sec=.02)
                actual = m.status()['gait']
                if actual=='unknown': continue
                cmd, status = schedule.tick({'x':0.,'y':0.},time.monotonic(),actual,.01,True,stopped=True)
                if cmd: request.publish(String(data=cmd))
                if status['confirmed']:break
            assert signals and set(signals)=={'stairs'} and actual=='stairs' and status['motion_allowed']
            print(name, 'feedback:',actual, 'simulated code:',state['raw'], 'confirmed:',status['confirmed'])
            node.destroy_subscription(a);node.destroy_subscription(b)
            node.destroy_publisher(feedback);node.destroy_publisher(request)
            inputs.close();m.close();atlas_bridge.close_channels()
        assert all(node.count_publishers(t)==0 for t in ('/cmd_vel','/NAV_CMD','/GAIT'))
    finally:
        server.stop(0).wait();node.destroy_node();rclpy.shutdown()


if __name__ == '__main__':
    run()
