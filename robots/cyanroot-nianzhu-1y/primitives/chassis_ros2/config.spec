# Driver CMD_INIT configuration; values below are package defaults, not
# calibrated Nianzhu-1Y settings. Set overrides in robonix_manifest*.yaml.
# Invalid documented values fail initialization. See README.md and the
# configuration module for backend prerequisites and cross-field checks.
# All numeric limits must be finite; positive means > 0; percent is (0,100].
# positive_or_null means null or a finite number > 0.
# name means a non-empty string; path means a string (possibly empty).
# default_move_duration_sec <= max_move_duration_sec;
# nav_min_percentage <= nav_default_percentage;
# scan_range_min_m < scan_range_max_m.
# Navigation needs a measured nav_max_linear_mps for the ROS 2 backend.
# Example override: {backend: fake, laser_frame: laser_link}.
config:
  # float, m/s; positive.
  # Upper bound on commanded chassis linear speed.
  max_linear_mps: 0.2
  # float, rad/s; positive.
  # Upper bound on commanded yaw rate.
  max_angular_rps: 0.3
  # float, metres; positive.
  # Maximum absolute distance of a bounded forward move.
  max_forward_m: 2.0
  # float, degrees; positive.
  # Maximum absolute angle of a bounded rotation.
  max_rotate_deg: 360.0
  # float, seconds; positive.
  # Duration used when a velocity move omits its duration.
  default_move_duration_sec: 1.0
  # float, seconds; positive.
  # Maximum accepted velocity-move duration.
  max_move_duration_sec: 10.0
  # float, seconds; positive.
  # Stop velocity output when no fresh Twist arrives within this interval.
  twist_timeout_sec: 0.5
  # float, seconds; positive.
  # Period of the motion watchdog and control tick.
  control_period_sec: 0.05
  # null or number, m/s; positive_or_null.
  # Physical maximum navigation speed; null uses backend discovery, which the vendor ROS 2 node cannot provide.
  nav_max_linear_mps: null
  # float, percent; percent.
  # Initial navigation speed percentage of the physical maximum.
  nav_default_percentage: 50.0
  # float, percent; percent.
  # Minimum navigation speed percentage accepted by speed adjustment.
  nav_min_percentage: 10.0
  # float, percent; percent.
  # Percentage-point change for faster/slower navigation requests.
  nav_step_percentage: 10.0
  # float, degrees; positive.
  # Angular spacing of the exported laser scan.
  scan_angle_increment_deg: 1.0
  # float, metres; positive.
  # Minimum valid laser-scan range.
  scan_range_min_m: 0.05
  # float, metres; positive.
  # Maximum valid laser-scan range.
  scan_range_max_m: 25.0
  # str; name.
  # Parent coordinate frame of exported odometry.
  odom_frame: odom
  # str; name.
  # Robot base coordinate frame in odometry.
  base_frame: base_link
  # str; name.
  # Coordinate frame of map poses and occupancy grids.
  map_frame: map
  # str; name.
  # Coordinate frame stamped on exported laser scans; match the robot URDF.
  laser_frame: laser
  # str; name.
  # Coordinate frame stamped on exported IMU measurements.
  imu_frame: imu_link
  # str; one of ('fake', 'ros2').
  # Select the vendor device adapter or an in-process fake for testing.
  backend: fake
  # str; name.
  # Directory holding ROS 2 map files; relative paths use the package working directory.
  map_dir: maps
  # str; name.
  # Namespace prefix for ROS 2 topics exported by this primitive.
  topic_prefix: /slamware_chassis
  # float, seconds; positive.
  # Base publication-loop interval.
  publish_period_sec: 0.05
  # float, seconds; positive.
  # Interval between chassis health updates.
  health_period_sec: 1.0
  # float, seconds; positive.
  # Interval between map updates.
  map_period_sec: 1.0
  # float, seconds; positive.
  # Interval between laser-scan updates.
  scan_period_sec: 0.1
  # str; name.
  # Fully qualified name of the running vendor ROS 2 node.
  vendor_node: /slamware_ros_sdk_server_node
  # str; name.
  # Vendor ROS 2 Twist input topic.
  vendor_cmd_vel_topic: /cmd_vel
  # str; name.
  # Vendor service used to download the base map.
  vendor_get_map_service: /sync_get_stcm
  # str; name.
  # Vendor service used to upload a saved map.
  vendor_set_map_service: /sync_set_stcm
  # float, seconds; positive.
  # Maximum age of vendor feedback before the device is considered unavailable.
  device_timeout_sec: 1.0
  # float, seconds; positive.
  # Deadline for initial vendor connection and feedback.
  connect_timeout_sec: 5.0
  # float, seconds; positive.
  # Deadline for a vendor ROS 2 service response.
  service_timeout_sec: 5.0
  # float, metres; positive.
  # Position error accepted as reaching a navigation goal.
  nav_goal_tolerance_m: 0.15
  # float, degrees; positive.
  # Yaw error accepted as reaching a navigation goal.
  nav_goal_yaw_tolerance_deg: 10.0
  # float, m/s; positive.
  # Linear-speed threshold used to detect a stationary base.
  nav_still_linear_mps: 0.02
  # float, rad/s; positive.
  # Yaw-rate threshold used to detect a stationary base.
  nav_still_angular_rps: 0.05
  # float, seconds; positive.
  # Stationary interval required before reporting a navigation goal complete.
  nav_settle_sec: 1.0
  # float, seconds; positive.
  # Stationary interval used to declare stalled navigation.
  nav_stall_sec: 15.0
