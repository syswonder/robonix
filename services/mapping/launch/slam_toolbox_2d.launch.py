# SPDX-License-Identifier: MulanPSL-2.0
"""2D SLAM with slam_toolbox, wired to the mapping service's contract surface.

slam_toolbox does scan matching against a pose graph and nothing else: it owns
`/map` and the `map → odom` transform, has no visual loop closure to reject, no
database, and no GPU. That is the point of having it next to RTAB-Map — on a
planar indoor robot with a 2D lidar it is the cheap, predictable option, and its
pose graph serializes to two files instead of a sqlite database.

Two adapters keep the exported surface complete:
  tf_to_pose.py            map → base_link  →  `service/map/pose`
  scan_to_map_outputs.py   scans → map-frame cloud, SLAM pose → `service/map/odom`

Everything deployment-specific (scan topic, frames, mode) arrives as launch
arguments; `start_engine.sh` fills them from the resolved contract topics.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def slam_toolbox_params(*, scan_topic, base_frame, odom_frame, map_frame, use_sim_time,
                        mode, resolution, max_laser_range, travel_distance,
                        travel_heading, scan_buffer, loop_distance,
                        loop_search_space=None, loop_response_coarse=0.4,
                        loop_response_fine=0.5, loop_max_variance_coarse=2.0,
                        use_response_expansion=None, min_distance_penalty=None,
                        ceres_loss_function=None) -> dict:
    """The deployment's slam_toolbox tuning, shared by both of its launches.

    The localization node is a different executable started later, and when it
    was given a hand-typed subset of these the loop-closure gates fell back to
    slam_toolbox's stock values -- a wrong loop closure then wrenched a freshly
    relocalized robot two metres sideways. One dict, two launches.
    """
    common = {"use_sim_time": use_sim_time}
    params = {
        **common,
        "odom_frame": odom_frame,
        "map_frame": map_frame,
        "base_frame": base_frame,
        "scan_topic": scan_topic,
        # `mapping` builds a new graph; `localization` needs a serialized graph,
        # which map_ops supplies through the deserialize service after start.
        "mode": "localization" if mode == "localization" else "mapping",
        "resolution": resolution,
        "max_laser_range": max_laser_range,
        "transform_publish_period": 0.02,
        # Keep live mapping responsive; saved-map localization needs less
        # frequent grid reconstruction, independently of scan matching / TF.
        "map_update_interval": 10.0 if mode == "localization" else 1.0,
        # Scan matching. slam_toolbox's stock values assume a robot that covers
        # ground; an indoor platform creeping at ~0.15 m/s adds a node only every
        # 1.5 s at the stock 0.2 m, and the running window then spans the whole
        # room, so the defaults here are the deployment's and can be overridden
        # per robot from the resolved contract (see start_engine.sh).
        "minimum_travel_distance": travel_distance,
        # Turning in place does not move the robot, so the distance trigger adds
        # no nodes through a turn and the heading trigger is the only one that
        # does; it is the parameter that decides yaw error on a robot that
        # pivots as much as it drives.
        "minimum_travel_heading": travel_heading,
        # The buffer is a sliding window of scans matched against each other:
        # scan_buffer_size * minimum_travel_distance is the distance it spans,
        # which should stay near the room scale, not far beyond it.
        "scan_buffer_size": scan_buffer,
        "scan_buffer_maximum_scan_distance": max(3.0, scan_buffer * travel_distance),
        # Loop closure is what fixes accumulated drift, and also the only thing
        # that can wrench a good map — the failure RTAB-Map showed here. Keeping
        # the search radius near the room scale and the acceptance response high
        # means a loop is only closed where the robot has genuinely been before.
        "do_loop_closing": True,
        "loop_search_maximum_distance": loop_distance,
        "loop_match_minimum_response_fine": loop_response_fine,
        "loop_match_minimum_response_coarse": loop_response_coarse,
        "loop_match_maximum_variance_coarse": loop_max_variance_coarse,
        "minimum_time_interval": 0.2,
        # Scan-match acceptance for consecutive nodes; below this the odometry
        # link is kept as-is rather than corrected by a poor match.
        "link_match_minimum_response_fine": 0.15,
        "link_scan_maximum_distance": 1.5,
        "stack_size_to_use": 40000000,
    }
    if loop_search_space is not None:
        params["loop_search_space_dimension"] = loop_search_space
    if use_response_expansion is not None:
        params["use_response_expansion"] = use_response_expansion
    if min_distance_penalty is not None:
        params["minimum_distance_penalty"] = min_distance_penalty
    if ceres_loss_function:
        params["ceres_loss_function"] = ceres_loss_function
    return params


def regional_rebuild_environment(enabled):
    """Preload the adapter into this mapping node only, never adapters/localization."""
    if not enabled:
        return {}
    library = os.path.join(_PKG_DIR, "rbnx-build", "slam-graph-tool", "libslam_rebuild_matching.so")
    if not os.path.isfile(library):
        raise RuntimeError("build the regional-rebuild matching adapter before starting this preparation")
    preload = library
    if os.environ.get("LD_PRELOAD"):
        preload += ":" + os.environ["LD_PRELOAD"]
    return {"LD_PRELOAD": preload}


def mapping_executable():
    executable = os.path.join(_PKG_DIR, "rbnx-build", "slam-graph-tool", "map_slam_mapping_node")
    if not os.path.isfile(executable) or not os.access(executable, os.X_OK):
        raise RuntimeError("Build the mapping adapter: bash scripts/build_slam_graph_tool.sh")
    return executable


def mapping_process_environment(regional, source_graph):
    """Handle sparse saved graphs in the SLAM process, not the scan/TF helpers."""
    if regional:
        # Regional matching already walks actual StateId keys and has its own
        # empty-reference policy. Do not override it with ordinary matching.
        return regional_rebuild_environment(True)
    if not source_graph:
        return {}
    library = os.path.join(_PKG_DIR, "rbnx-build", "slam-graph-tool", "libslam_sparse_chains.so")
    if not os.path.isfile(library):
        raise RuntimeError("build the saved-graph chain adapter before continuing mapping")
    preload = library
    if os.environ.get("LD_PRELOAD"):
        preload += ":" + os.environ["LD_PRELOAD"]
    return {"LD_PRELOAD": preload}


def _launch_setup(context, *args, **kwargs):
    """Build the node list. Side effects: none."""
    scan_topic = LaunchConfiguration("scan_topic").perform(context)
    base_frame = LaunchConfiguration("base_frame").perform(context)
    odom_frame = LaunchConfiguration("odom_frame").perform(context)
    map_frame = LaunchConfiguration("map_frame").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    mode = LaunchConfiguration("map_mode").perform(context).strip().lower()
    resolution = float(LaunchConfiguration("resolution").perform(context))
    max_laser_range = float(LaunchConfiguration("max_laser_range").perform(context))
    travel_distance = float(LaunchConfiguration("minimum_travel_distance").perform(context))
    travel_heading = float(LaunchConfiguration("minimum_travel_heading").perform(context))
    scan_buffer = int(float(LaunchConfiguration("scan_buffer_size").perform(context)))
    loop_distance = float(LaunchConfiguration("loop_search_maximum_distance").perform(context))

    def _opt(name):
        try:
            return LaunchConfiguration(name).perform(context).strip()
        except KeyError:
            return ""

    raw_space = _opt("loop_search_space_dimension")
    raw_coarse = _opt("loop_match_minimum_response_coarse")
    raw_fine = _opt("loop_match_minimum_response_fine")
    raw_var = _opt("loop_match_maximum_variance_coarse")
    raw_expand = _opt("use_response_expansion").lower()
    raw_penalty = _opt("minimum_distance_penalty")
    raw_loss = _opt("ceres_loss_function")

    slam_params = slam_toolbox_params(
        scan_topic=scan_topic, base_frame=base_frame, odom_frame=odom_frame,
        map_frame=map_frame, use_sim_time=use_sim_time, mode=mode,
        resolution=resolution, max_laser_range=max_laser_range,
        travel_distance=travel_distance, travel_heading=travel_heading,
        scan_buffer=scan_buffer, loop_distance=loop_distance,
        loop_search_space=float(raw_space) if raw_space else None,
        loop_response_coarse=float(raw_coarse) if raw_coarse else 0.4,
        loop_response_fine=float(raw_fine) if raw_fine else 0.5,
        loop_max_variance_coarse=float(raw_var) if raw_var else 2.0,
        use_response_expansion=(raw_expand == "true") if raw_expand in ("true", "false") else None,
        min_distance_penalty=float(raw_penalty) if raw_penalty else None,
        ceres_loss_function=raw_loss or None)
    sim_time = "true" if use_sim_time else "false"
    bootstrap = {name: LaunchConfiguration(name).perform(context) for name in (
        "map_file_name", "start_x", "start_y", "start_yaw",
        "anchor_odom_x", "anchor_odom_y", "anchor_odom_yaw", "sensor_signature")}
    gate_args = ["-p", "scan_height_guard_enabled:=" +
                 LaunchConfiguration("scan_height_guard_enabled").perform(context)]
    for key, value in bootstrap.items():
        if value != "":
            gate_args += ["-p", f"{key}:={value}"]
    slam_params["scan_topic"] = "/slam_toolbox/input_scan"
    regional = LaunchConfiguration("regional_rebuild").perform(context).lower() == "true"
    rebuild_env = mapping_process_environment(regional, bootstrap["map_file_name"])
    # A fresh graph has no candidate frame to quarantine. Switch both ends
    # together so the gate never echoes the mapper's public transform.
    remappings = [("/map", "/slam_toolbox/map"),
                  ("/map_metadata", "/slam_toolbox/map_metadata")]
    if mode == "mapping" and not bootstrap["map_file_name"] and not regional:
        gate_args += ["-p", "direct_tf:=true"]
    else:
        remappings.append(("/tf", "/slam_toolbox/internal_tf"))
    # The two adapters are standalone scripts under scripts/, not ros2
    # entrypoints registered in a setup.py, so they are run the same way
    # rtabmap_2d.launch.py runs tf_to_pose: ExecuteProcess with python3.
    return [
        ExecuteProcess(cmd=["python3", os.path.join(_PKG_DIR, "scripts", "slam_scan_gate.py"),
                            "--ros-args", "-p", f"use_sim_time:={sim_time}",
                            "-p", f"scan_topic:={scan_topic}",
                            "-p", f"map_frame:={map_frame}",
                            "-p", f"odom_frame:={odom_frame}", "-p", f"base_frame:={base_frame}",
                            *gate_args], name="slam_scan_gate", output="screen"),
        # The engine's grid goes through map_cover_robot, which publishes /map.
        Node(executable=mapping_executable(),
             name="slam_toolbox", output="screen", parameters=[slam_params],
             additional_env=rebuild_env,
             remappings=remappings),
        ExecuteProcess(
            cmd=["python3", os.path.join(_PKG_DIR, "scripts", "map_cover_robot.py"),
                 "--ros-args",
                 "-p", f"use_sim_time:={sim_time}",
                 "-p", f"map_frame:={map_frame}",
                 "-p", f"base_frame:={base_frame}"],
            name="map_cover_robot", output="screen"),
        ExecuteProcess(
            cmd=["python3", os.path.join(_PKG_DIR, "scripts", "tf_to_pose.py"),
                 "--ros-args",
                 "-p", f"use_sim_time:={sim_time}",
                 "-p", f"map_frame:={map_frame}",
                 "-p", f"base_frame:={base_frame}",
                 "-p", "publish_rate_hz:=10.0",
                 "-p", "topic:=/robonix/map/pose"],
            name="tf_to_pose", output="screen"),
        ExecuteProcess(
            cmd=["python3", os.path.join(_PKG_DIR, "scripts", "scan_to_map_outputs.py"),
                 "--scan-topic", scan_topic, "--map-frame", map_frame,
                 "--cloud-topic", LaunchConfiguration("map_cloud_topic").perform(context),
                 "--base-frame", base_frame,
                 "--ros-args", "-p", f"use_sim_time:={sim_time}"],
            name="scan_to_map_outputs", output="screen"),
    ]


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments start_engine.sh passes and build the stack."""
    return LaunchDescription([
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("map_cloud_topic", default_value="/robonix/map/cloud"),
        DeclareLaunchArgument("scan_height_guard_enabled", default_value="false"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("map_mode", default_value="mapping"),
        DeclareLaunchArgument("map_file_name", default_value=""),
        DeclareLaunchArgument("regional_rebuild", default_value="false"),
        DeclareLaunchArgument("sensor_signature", default_value=""),
        *[DeclareLaunchArgument(name, default_value="0.0") for name in (
            "start_x", "start_y", "start_yaw", "anchor_odom_x", "anchor_odom_y", "anchor_odom_yaw")],
        DeclareLaunchArgument("resolution", default_value="0.05"),
        DeclareLaunchArgument("max_laser_range", default_value="12.0"),
        # Sized for a slow indoor platform in a room-scale map; start_engine.sh
        # overrides them from the resolved contract when a deployment sets them.
        DeclareLaunchArgument("minimum_travel_distance", default_value="0.1"),
        DeclareLaunchArgument("minimum_travel_heading", default_value="0.1"),
        DeclareLaunchArgument("scan_buffer_size", default_value="30"),
        DeclareLaunchArgument("loop_search_maximum_distance", default_value="2.5"),
        DeclareLaunchArgument("loop_search_space_dimension", default_value=""),
        DeclareLaunchArgument("loop_match_minimum_response_coarse", default_value=""),
        DeclareLaunchArgument("loop_match_minimum_response_fine", default_value=""),
        DeclareLaunchArgument("loop_match_maximum_variance_coarse", default_value=""),
        DeclareLaunchArgument("use_response_expansion", default_value=""),
        DeclareLaunchArgument("minimum_distance_penalty", default_value=""),
        DeclareLaunchArgument("ceres_loss_function", default_value=""),
        OpaqueFunction(function=_launch_setup),
    ])
