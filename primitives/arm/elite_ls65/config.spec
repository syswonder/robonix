
config:
  transport: sdk # sdk | sim
  host: 192.168.1.21
  rtsi_port: 30004
  primary_port: 30001
  dashboard_port: 29999
  motion_backend: elite_driver
  local_ip: ""
  motion_connect_timeout_s: 30.0
  headless_mode: true
  joint_names:
    - shoulder_pan_joint
    - shoulder_lift_joint
    - elbow_joint
    - wrist_1_joint
    - wrist_2_joint
    - wrist_3_joint
  base_frame: base_link
  tool_frame: tool0
  topic_prefix: /elite_arm

  pick_trial: false
  motion_enabled: false
  poll_hz: 25.0
  rtsi_hz: 125.0

  workspace:
    min: [-1.0, -1.0, 0.0]
    max: [1.0, 1.0, 1.5]
  cartesian_motion: linear
  move_time_s: 3.0
  joint_speed_rad_s: 0.5
  joint_accel_rad_s2: 1.0
  linear_speed_m_s: 0.1
  linear_accel_m_s2: 0.3
  max_joint_step_rad: 0.6
  max_tcp_step_m: 0.4
  joint_tolerance_rad: 0.01
  tcp_tolerance_m: 0.005


  auto_power_on: false

  sim:
    initial_joints: [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
    tcp_pose: [0.4, 0.0, 0.5, 0.0, 3.14159, 0.0]
