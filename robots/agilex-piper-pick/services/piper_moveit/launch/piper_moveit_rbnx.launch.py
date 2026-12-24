"""Launch the optional Piper MoveIt stack.

The mock controller publishes command echoes on /arm/joint_states. The
current shared Piper driver subscribes to /arm/joint_command, so this
launch needs a verified command bridge and measured feedback before use
with physical hardware.
"""
from moveit_configs_utils import MoveItConfigsBuilder
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "piper", package_name="piper_with_gripper_moveit"
    ).to_moveit_configs()
    launch_package_path = moveit_config.package_path

    ld = LaunchDescription()

    # ── 1. virtual joints (upstream-provided; arm/world ←→ arm/base_link) ───
    virtual_joints_launch = launch_package_path / "launch/static_virtual_joint_tfs.launch.py"
    if virtual_joints_launch.exists():
        ld.add_action(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(virtual_joints_launch))))

    # ── 2. RSP (with frame_prefix="arm/") + world ↔ arm/world bridge ────────
    # Upstream's rsp.launch.py publishes both. Sourcing it via
    # IncludeLaunchDescription picks up future upstream tweaks for free.
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(launch_package_path / "launch/rsp.launch.py"))))

    # ── 3. extra TF bridge link6 → arm/link6 (see file header) ──────────────
    # Identity transform. The two link6 bodies are physically the same
    # rigid body — Stage 3A's URDF and our prefixed RSP both describe
    # it, just under different frame names.
    ld.add_action(Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="piper_moveit_link6_bridge",
        arguments=["0", "0", "0", "0", "0", "0", "link6", "arm/link6"],
        output="screen",
    ))

    # ── 4. move_group ───────────────────────────────────────────────────────
    _generate_move_group_launch(ld, moveit_config)

    # The mock controller supplies trajectory actions. Its output must be
    # bridged to the Piper driver before hardware execution is supported.
    ld.add_action(Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            moveit_config.robot_description,
            str(moveit_config.package_path / "config/ros2_controllers.yaml"),
        ],
        output="screen",
        remappings=[
            ("joint_states", "/arm/joint_states"),
        ],
    ))

    # spawn_controllers reads `controller_names` from
    # moveit_controllers.yaml (arm_controller + gripper_controller)
    # and spawns each via `controller_manager/spawner`.
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(launch_package_path / "launch/spawn_controllers.launch.py"))))

    # ── 6. moveit_control_node_yolo (the C++ grasp executor) ────────────────
    # Vendored from piper_moveit_control. Subscribes /graspnet/grasps,
    # plans + executes via MoveGroupInterface.
    ld.add_action(DeclareLaunchArgument(
        "arm_group_name", default_value="arm",
        description="MoveIt planning group for the arm"))
    ld.add_action(DeclareLaunchArgument(
        "gripper_action_name",
        default_value="/gripper_controller/follow_joint_trajectory",
        description="Action name for gripper FollowJointTrajectory"))
    ld.add_action(DeclareLaunchArgument(
        "end_effector_link", default_value="link6",
        description=(
            "End effector link name as it appears in the URDF/SRDF "
            "robot model. MUST match the URDF link name (e.g. 'link6'), "
            "NOT the prefixed TF frame name (e.g. 'arm/link6'). MoveIt's "
            "PositionConstraint / OrientationConstraint look this up in "
            "the kinematic model — using the prefixed TF name causes "
            "'Link arm/link6 not found in model piper' + 'Unable to "
            "construct goal representation' + 'Catastrophic failure' "
            "during plan(). Upstream piper_ros's "
            "piper_moveit_control/launch/moveit_control.launch.py also "
            "uses 'link6' (verified against the working version)."),))

    moveit_control_node_yolo = Node(
        package="piper_moveit_control",
        executable="moveit_control_node_yolo",
        name="moveit_control_node_yolo",
        output="screen",
        parameters=[{
            "arm_group_name":     LaunchConfiguration("arm_group_name"),
            "gripper_action_name": LaunchConfiguration("gripper_action_name"),
            "end_effector_link":  LaunchConfiguration("end_effector_link"),
        }],
    )
    ld.add_action(moveit_control_node_yolo)

    return ld


def _generate_move_group_launch(ld, moveit_config):
    """Configure MoveIt with the legacy mock controller state topic."""
    ld.add_action(DeclareBooleanLaunchArg("debug", default_value=False))
    ld.add_action(DeclareBooleanLaunchArg(
        "allow_trajectory_execution", default_value=True))
    ld.add_action(DeclareBooleanLaunchArg(
        "publish_monitored_planning_scene", default_value=True))
    ld.add_action(DeclareLaunchArgument("capabilities", default_value=""))
    ld.add_action(DeclareLaunchArgument("disable_capabilities", default_value=""))
    ld.add_action(DeclareBooleanLaunchArg("monitor_dynamics", default_value=False))

    should_publish = LaunchConfiguration("publish_monitored_planning_scene")

    move_group_configuration = {
        "publish_robot_description_semantic": True,
        "allow_trajectory_execution": LaunchConfiguration("allow_trajectory_execution"),
        "capabilities": ParameterValue(
            LaunchConfiguration("capabilities"), value_type=str),
        "disable_capabilities": ParameterValue(
            LaunchConfiguration("disable_capabilities"), value_type=str),
        "publish_planning_scene": should_publish,
        "publish_geometry_updates": should_publish,
        "publish_state_updates": should_publish,
        "publish_transforms_updates": should_publish,
        "monitor_dynamics": False,
        "joint_states_topic": "/arm/joint_states",
        "planning_frame": "arm/world",
        "planning_scene_monitor": {"planning_frame": "arm/world"},
    }

    # Inject planning_frame override into the moveit_config dict
    # itself (some MoveIt versions read it from there).
    moveit_config_dict = moveit_config.to_dict()
    moveit_config_dict["planning_frame"] = "arm/world"
    if not isinstance(moveit_config_dict.get("planning_scene_monitor"), dict):
        moveit_config_dict["planning_scene_monitor"] = {}
    moveit_config_dict["planning_scene_monitor"]["planning_frame"] = "arm/world"

    move_group_params = [
        moveit_config_dict,
        move_group_configuration,
        {"use_sim_time": False},
    ]

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        remappings=[
            ("joint_states", "/arm/joint_states"),
        ],
        parameters=move_group_params,
    )
    ld.add_action(move_group_node)
