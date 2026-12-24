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
  # str; choice:sdk,fake.
  # Select the vendor device adapter or an in-process fake for testing.
  backend: sdk
  # str; path.
  # Directory holding SDK map files; relative paths use the package working directory.
  maps_dir: maps
  # str; path.
  # Base network address; required by the real SDK backend.
  sdk_host: ''
  # int; positive.
  # TCP port of the vendor base SDK endpoint.
  sdk_port: 1445
  # float, seconds; positive.
  # Deadline for connecting to the vendor base.
  sdk_connect_timeout_sec: 10.0
  # float, Hz; positive.
  # Odometry publication frequency.
  odom_rate_hz: 20.0
  # float, Hz; positive.
  # Laser-scan publication frequency.
  scan_rate_hz: 10.0
  # float, Hz; positive.
  # IMU publication frequency.
  imu_rate_hz: 50.0
  # float, Hz; positive.
  # Map-pose publication frequency.
  map_pose_rate_hz: 5.0
  # float, seconds; positive.
  # Interval between occupancy-grid publications.
  grid_period_sec: 2.0
  # float, seconds; positive.
  # Interval between chassis health updates.
  health_period_sec: 1.0
  # str; name.
  # ROS 2 Twist input topic owned by the primitive.
  cmd_vel_topic: /cmd_vel
  # str; name.
  # ROS 2 odometry output topic.
  odom_topic: /odom
  # str; name.
  # ROS 2 laser-scan output topic.
  scan_topic: /scan
  # str; name.
  # ROS 2 IMU output topic.
  imu_topic: /imu
  # str; name.
  # ROS 2 map-pose output topic.
  map_pose_topic: /map_pose
  # str; name.
  # ROS 2 occupancy-grid output topic.
  grid_topic: /map
