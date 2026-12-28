"""The Robonix binding serves exactly the manifest's contracts, and maps
request fields onto the contract layer correctly. Runs without robonix-api."""

import json
import math
from types import SimpleNamespace as NS

import yaml

from slamware_sdk_chassis import provider
from support import MANIFEST


def test_binding_serves_exactly_the_manifest_contracts():
    manifest = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
    declared = sorted(c["name"] for c in manifest["capabilities"])
    assert provider.declared_contracts() == declared


def test_move_request_maps_to_status_json(chassis):
    fields = dict(linear_x=0.0, linear_y=0.0, linear_z=0.0, angular_x=0.0, angular_y=0.0,
                  angular_z=0.0, duration_sec=0.0, forward_m=0.1, rotate_deg=0.0)
    reply = provider.RPCS["robonix/primitive/chassis/move"](chassis.core, NS(command=NS(**fields)))
    status = json.loads(reply["status"]["data"])
    assert status["mode"] == "forward" and status["status"] == "completed"


def test_navigate_request_converts_quaternion_to_yaw(chassis):
    yaw = 0.7
    goal = NS(header=NS(frame_id="map"),
              pose=NS(position=NS(x=1.0, y=2.0, z=0.0),
                      orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))
    reply = provider.RPCS["robonix/service/navigation/navigate"](chassis.core, NS(goal=goal))
    assert reply["accepted"] is True
    assert math.isclose(chassis.fake_state()["nav_goal"][2], yaw)


def test_map_and_speed_requests(chassis):
    rpc = provider.RPCS
    core = chassis.core
    assert rpc["robonix/service/map/save_map"](core, NS(map_id="a", note="n"))["ok"]
    load = NS(map_id="a", mode="", has_initial_pose=True, x=1.0, y=0.0, theta=0.0)
    assert rpc["robonix/service/map/load_map"](core, load)["ok"]
    assert math.isclose(rpc["robonix/service/map/get_pose"](core, NS())["x"], 1.0)
    persist = NS(percentage=70.0, run_id="", persist=True)
    assert rpc["robonix/service/navigation/set_speed_limit"](core, persist)["accepted"]
    health = rpc["robonix/primitive/health/state"](core, NS())
    assert health["state"]["readings"][0]["name"] == "battery"


def test_ros_builders_fill_messages():
    class Auto:
        def __getattr__(self, name):
            value = Auto()
            setattr(self, name, value)
            return value

    odom = provider.build_odom(Auto, {"frame_id": "odom", "child_frame_id": "base_link",
                                      "x": 1.0, "y": 2.0, "yaw": math.pi / 2,
                                      "vx": 0.1, "vy": 0.0, "wz": 0.2}, "stamp")
    assert odom.header.frame_id == "odom" and odom.header.stamp == "stamp"
    assert math.isclose(odom.pose.pose.orientation.z, math.sin(math.pi / 4))
    assert odom.twist.twist.angular.z == 0.2
