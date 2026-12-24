specVersion: 1
description: >-
  Configuration for the arm7aix_control service, passed verbatim to
  on_init(cfg). All fields are optional; defaults align with this deployment's
  arm7aix_controller configuration.
properties:
  dry_run:
    type: boolean
    default: false
    description: >-
      When true, MCP tools only log and do not publish ROS 2 messages or call
      the enable RPC (for integration testing without hardware).
  joint_names:
    type: array
    items:
      type: string
    default: [joint1, joint2, joint3, joint4, joint5, joint6, joint7]
    description: >-
      Ordered names of the seven joints. Must match kinematics.joint_names in
      the primitive's config/arm7aix.yaml.
  feedback_stale_sec:
    type: number
    default: 1.0
    minimum: 0.0
    description: >-
      Feedback age in seconds after which get_state.valid becomes false and
      motion tools stop waiting. Must be strictly greater than 0.
  motion_timeout_sec:
    type: number
    default: 30.0
    minimum: 0.0
    description: >-
      Maximum time in seconds that move_joint and move_pose wait for
      convergence after publishing; 0 returns immediately without waiting.
  joint_tolerance_rad:
    type: number
    default: 0.02
    minimum: 0.0
    description: >-
      Joint position tolerance in radians. All seven joints have reached the
      target when their error is below this value. Must be strictly greater than 0.
  pose_position_tolerance_m:
    type: number
    default: 0.005
    minimum: 0.0
    description: >-
      End-effector position tolerance in metres. The target is reached when
      the position error is below this value. Must be strictly greater than 0.
  pose_angle_tolerance_rad:
    type: number
    default: 0.03
    minimum: 0.0
    description: >-
      End-effector orientation tolerance in radians. The target is reached
      when the angle between the measured and target quaternions is below
      this value. Must be strictly greater than 0.
  topics:
    type: object
    default:
      joint_states: /arm7aix/joint_states
      end_pose: /arm7aix/end_pose
      joint_command: /arm7aix/joint_command
      pos_command: /arm7aix/pos_command
    description: >-
      Absolute ROS 2 topic names for the arm7aix_controller interface. Each
      name must match the corresponding config.*_topic of the primitive.
    properties:
      joint_states:
        type: string
        default: /arm7aix/joint_states
        description: Topic publishing measured joint feedback.
      end_pose:
        type: string
        default: /arm7aix/end_pose
        description: Topic publishing the measured end-effector pose.
      joint_command:
        type: string
        default: /arm7aix/joint_command
        description: Topic receiving named joint position commands.
      pos_command:
        type: string
        default: /arm7aix/pos_command
        description: Topic receiving Cartesian end-effector pose commands.
