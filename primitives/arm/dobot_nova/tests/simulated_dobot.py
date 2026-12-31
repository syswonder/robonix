# SPDX-License-Identifier: MulanPSL-2.0
"""Synthetic V4 controller used by the arm and PGI interlock tests."""
from types import SimpleNamespace
from unittest.mock import Mock


class Vector:
    def __init__(self, values):
        self.values = values

    def to_list(self):
        return list(self.values)


class Controller:
    def __init__(self):
        self.now = 100.
        self.pose = [629.9, -20, 260, 180, 0, 0]
        self.packet = SimpleNamespace(
            timestamp=1000, robot_type=-95, load=1., robot_mode=5, enable_status=True, error_status=False,
            collision_state=0, running_status=0, run_queued_cmd=0, pause_cmd_flag=0,
            program_state=0., current_command_id=12,
            drag_status=0, jog_status=0, user_coordinate=0, tool_coordinate=0,
            user_value=[0] * 6, tool_value=[0] * 6, tcp_speed_actual=Vector([0] * 6),
            joint_state=SimpleNamespace(q_actual=[1, 2, 3, 4, 5, 6], qd_actual=[0] * 6))
        self.robot_control = SimpleNamespace(
            GetPose=Mock(side_effect=self.get_pose), GetAngle=Mock(return_value="0,{1,2,3,4,5,6},GetAngle();"),
            RobotMode=Mock(side_effect=self.mode), GetErrorID=Mock(return_value="0,{[]},GetErrorID();"),
            Stop=Mock(return_value="0,{},Stop();"), InverseKin=Mock(return_value="0,{1,2,3,4,5,6},InverseKin();"))
        self.command_id = 12
        self.motion = SimpleNamespace(MovL=Mock(side_effect=self.move),
                                      GetCurrentCommandID=Mock(side_effect=self.queue))
        self._feedback_conn = Mock()
        self.StopFeedbackMonitor = Mock()
        self.Connect = Mock()
        self.Disconnect = Mock()
        self.callback = None

    def StartFeedbackMonitor(self, callback):
        self.callback = callback
        self.tick()

    def tick(self, seconds=.004):
        self.now += seconds
        self.packet.timestamp += 8
        self.packet.tool_vector_actual = Vector(self.pose)
        self.callback(self.packet)

    def get_pose(self, **kwargs):
        return "0,{" + ",".join(map(str, self.pose)) + "},GetPose(user=0,tool=0);"

    def mode(self):
        self.tick()
        return f"0,{{{self.packet.robot_mode}}},RobotMode();"

    def queue(self):
        self.tick()
        return f"0,{{{self.command_id}}},GetCurrentCommandID();"

    def move(self, pose, coord_type, **kwargs):
        self.pose = list(pose)
        self.command_id += 1
        self.packet.current_command_id = self.command_id
        return f"0,{{{self.command_id}}},MovL();"
