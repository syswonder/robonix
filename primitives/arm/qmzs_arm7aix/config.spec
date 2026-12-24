# ARM7AIX Robonix primitive configuration passed to lifecycle CMD_INIT.
config:
  # Type: string path; default: config/arm7aix.yaml, relative to the package
  # root. An absolute path is also accepted, and a deployment manifest may
  # override it when the hardware configuration lives with the deployment.
  # The file must exist and be readable.
  # Hardware effect: selects the serial device, seven motor IDs, URDF, joint
  # limits, and low-level motion/safety parameters used by the SDK.
  sdk_config: config/arm7aix.yaml

  # Type: absolute ROS 2 topic name (string; must start with /).
  # Defaults shown below. These select where measured feedback is published.
  state_topic: /arm7aix/joint_states
  end_pose_topic: /arm7aix/end_pose

  # Type: absolute ROS 2 topic name (string; must start with /).
  # These topics accept motion targets; publishing a valid target can enable
  # the motors and move the physical arm.
  joint_command_topic: /arm7aix/joint_command
  pos_command_topic: /arm7aix/pos_command
  # These package-local topic_in controls use std_msgs/msg/Empty.
  # joint_enable enables all seven drives in POS_VEL at measured positions.
  # joint_disable cancels motion and disables all drives; the arm may lose hold torque.
  joint_enable_topic: /arm7aix/joint_enable
  joint_disable_topic: /arm7aix/joint_disable

  # Type: finite float, rad/s; default 0.5; allowed range: > 0.
  # Sets the maximum planned speed for joint targets. Actual motion may be
  # slower due to per-joint velocity, acceleration, jerk, and safety limits
  # in sdk_config. A larger value can make physical motion faster.
  joint_command_speed_rad_s: 0.5

  # Type: finite float, m/s; default 0.15; allowed range: > 0.
  # Sets the TCP translation speed limit for endpoint-only pos_command. The
  # trajectory moves in joint space; intermediate TCP positions are not fixed.
  # TCP linear acceleration/deceleration is limited by
  # motion.cartesian_acceleration_m_s2 in sdk_config, and the requested speed is
  # still capped by motion.cartesian_velocity_m_s.
  pos_command_linear_speed_m_s: 0.15
  # Deprecated alias: pos_command_speed_m_s is read when the new key is absent.
  # The new key takes precedence when both are set.

  # Type: finite float, seconds; default 0.05; allowed range: > 0.
  # Controls the ROS feedback publication interval (20 Hz by default), not the
  # SDK motor command loop. Smaller values increase host/ROS load.
  state_period_sec: 0.05

  # Type: finite float, seconds; default 2.0; allowed range: > 0.
  # Maximum wait for fresh seven-axis feedback when connecting. If exceeded,
  # primitive activation fails and motion commands remain unavailable.
  feedback_timeout_sec: 2.0

  # Type: string; default: kinematics.base_link from sdk_config.
  # Must exactly match that configured link. Pose messages contain no frame_id;
  # this defines the physical reference frame used by pos_command/end_pose.
  pose_frame: base_link

# Example deployment override (the bundled defaults are the same):
# config:
#   sdk_config: config/arm7aix.yaml
#   state_topic: /arm7aix/joint_states
#   end_pose_topic: /arm7aix/end_pose
#   joint_command_topic: /arm7aix/joint_command
#   pos_command_topic: /arm7aix/pos_command
#   joint_enable_topic: /arm7aix/joint_enable
#   joint_disable_topic: /arm7aix/joint_disable
#   joint_command_speed_rad_s: 0.5
#   pos_command_linear_speed_m_s: 0.15
#   state_period_sec: 0.05
#   feedback_timeout_sec: 2.0
#   pose_frame: base_link
# Before changing speed or the SDK config, verify the arm's current limits and workspace.
