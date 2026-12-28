"""Check both deployment profiles without starting a controller or chassis."""

import json
from pathlib import Path
import runpy

import pytest
import yaml

from outdoor_nav.configuration import validate


ROOT = Path(__file__).resolve().parents[1]
RANGER = "outdoor_dwb_critics::DelayAwareDWBController"
GRID = {"rolling": True, "width": 200, "height": 200, "origin": [-100., -100.], "resolution": .1}


def test_ranger_uses_smoother_history_and_external_feedback():
    path = ROOT / "config/nav2_params.ranger.yml"
    runtime = validate({"params_file": str(path)})
    assert runtime["ranger_segments"] and runtime["global_grid"] == GRID
    assert not runtime["policy"]["motion_enabled"]
    assert runtime["policy"]["min_angular_speed_rps"] == .01
    override = validate({"params_file": str(path), "policy": {"min_angular_speed_rps": 0.}})
    assert override["policy"]["min_angular_speed_rps"] == 0.
    standard = validate({"params_file": str(ROOT / "config/nav2_params.example.yml")})
    assert standard["policy"]["min_angular_speed_rps"] == 0.
    for option in ("ranger_mid360", "low_latency_inputs"):
        assert runtime["policy"][option] is False
        with pytest.raises(ValueError, match=option):
            validate({"params_file": str(path), "policy": {option: "false"}})
    params = yaml.safe_load(path.read_text())
    controller = params["controller_server"]["ros__parameters"]
    smoother = params["velocity_smoother"]["ros__parameters"]
    assert controller["odom_topic"] == smoother["odom_topic"] == "/outdoor/odom"
    assert smoother["smoothing_frequency"] == 20
    follow = controller["FollowPath"]
    assert follow["plugin"] == RANGER
    assert follow["steering_delay_s"] == .14
    assert follow["trajectory_generator_name"] == "outdoor_dwb_critics::DelayTrajectoryGenerator"
    assert follow["steering_command_history_topic"] == "/navigation/controller_command"
    assert follow["StraightPreview.class"] == "outdoor_dwb_critics::StraightPreviewCritic"
    assert {"BaseObstacle", "StraightPreview"} <= set(follow["critics"])
    assert (follow["vx_samples"], follow["vtheta_samples"], follow["sim_time"]) == (12, 120, 3.0)


@pytest.fixture
def ranger_deployment(tmp_path):
    entry, = yaml.safe_load((ROOT / "config/deployment.ranger.yaml").read_text())["service"]
    checkout = tmp_path / entry["path"]
    checkout.parent.mkdir(parents=True)
    checkout.symlink_to(ROOT, target_is_directory=True)
    assert (checkout / entry["manifest"]).is_file()
    return validate(entry["config"], base=tmp_path)


def test_ranger_deployment_is_ready_for_nonmotion_checks(ranger_deployment):
    runtime = ranger_deployment
    policy = runtime["policy"]
    assert runtime["ranger_segments"] and runtime["global_grid"] == GRID
    assert runtime["provider_ids"] == {"cloud": "mid360_lidar", "localization": "localization_outdoor"}
    assert runtime["topic_remap"]["tf"] == "/outdoor/tf"
    assert not policy["motion_enabled"] and not policy["calibrated"]
    assert runtime["velocity_output_topic"] == "/robonix/nomotion/outdoor_cmd_vel"
    assert policy["ranger_mid360"] and policy["low_latency_inputs"] and policy["obstacle_layer_enabled"]
    assert policy["min_angular_speed_rps"] == .01 and policy["nav2_angular_deadband_rps"] == 0.
    assert policy["max_speed_mps"] == .3 and policy["max_angular_speed_rps"] == .4
    assert policy["stopped_linear_mps"] == .1 and policy["transform_tolerance_s"] == 3.


def test_ranger_guard_floor_applies_only_to_nonzero_output(ranger_deployment):
    import time
    from types import SimpleNamespace
    from unittest.mock import Mock

    pytest.importorskip("rclpy")
    from geometry_msgs.msg import Twist
    from outdoor_nav.guard import Watchdog

    now = time.monotonic()
    guard = SimpleNamespace(config=ranger_deployment["policy"], ready=True, conflict=False,
                            diagnostic=False, command=Twist(), geo_at=now, scan_at=now, command_at=now,
                            pub=Mock(topic_name="/test"), status_pub=Mock())
    guard.command.angular.z = .2
    Watchdog.tick(guard)
    assert guard.pub.publish.call_args.args[0].angular.z == 0.
    guard.config["motion_enabled"] = True  # In-memory mock publisher only.
    for command, expected in [(0., 0.), (.003, .01), (-.003, -.01), (.03, .03), (.5, .4)]:
        guard.command.angular.z = command
        Watchdog.tick(guard)
        assert guard.pub.publish.call_args.args[0].angular.z == expected


@pytest.mark.parametrize("profile", ["example", "ranger"])
def test_launch_preserves_controller_and_deployment_policy(tmp_path, profile, ranger_deployment):
    launch = pytest.importorskip("launch")
    pytest.importorskip("launch_ros")
    validated = ranger_deployment if profile == "ranger" else validate({
        "params_file": str(ROOT / "config/nav2_params.example.yml"),
        "policy": {"max_speed_mps": .27},
    })
    speed = .3 if profile == "ranger" else .27
    validated["run_dir"] = str(tmp_path)
    runtime = tmp_path / "runtime.json"
    assert validated["ranger_segments"] == (profile == "ranger")
    runtime.write_text(json.dumps(validated))
    context = launch.LaunchContext()
    context.launch_configurations["runtime"] = str(runtime)
    runpy.run_path(str(ROOT / "outdoor_nav/service.launch.py"))["nodes"](context)
    params = yaml.safe_load((tmp_path / "effective_nav2.yaml").read_text())
    controller = params["controller_server"]["ros__parameters"]
    assert controller["controller_plugins"] == ["FollowPath", "StairsFollowPath"]
    expected = RANGER if profile == "ranger" else "dwb_core::DWBLocalPlanner"
    assert controller["FollowPath"]["plugin"] == expected
    assert controller["FollowPath"]["max_vel_x"] == speed
    if profile == "ranger":
        assert controller["FollowPath"]["transform_tolerance"] == .2
        assert controller["FollowPath"]["steering_delay_s"] == .14
        assert controller["FollowPath"]["trans_stopped_velocity"] == .03
        assert controller["FollowPath"]["min_speed_theta"] == 0.
        for name in ("global_costmap", "local_costmap"):
            assert params[name][name]["ros__parameters"]["transform_tolerance"] == .2
    assert params["velocity_smoother"]["ros__parameters"]["max_velocity"][0] == speed
    grid = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert grid["rolling_window"] == (profile == "ranger")
    assert grid["width"] == grid["height"] == 200
    assert grid["resolution"] == .1
    assert grid["update_frequency"] == grid["publish_frequency"] == 2.
    assert grid["always_send_full_costmap"]
