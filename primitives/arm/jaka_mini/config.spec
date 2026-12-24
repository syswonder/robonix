config:
  # string, required, no default.
  # JAKA controller IP address (jkrc manages its own TCP ports).
  ip: 10.5.5.100

  # bool, default: false. SAFETY GATE.
  # When false, joint_command / pos_command and the arm motion MCP/gRPC calls
  # are rejected with a rate-limited warning; only feedback and metadata are
  # published. Gripper motion has its own motion_enabled in jaka_gripper;
  # keep both gates aligned — the gripper only releases on shutdown while its
  # own gate is true, and this arm may still home while its gate is true.
  # Follow the staged acceptance flow: boot with false (read-only arm), verify
  # feedback and estop, then enable.
  motion_enabled: false

  # float, rad/s, default: 1.0; must be > 0.
  # Joint move speed passed to jkrc joint_move (100% ≈ 180 deg/s hardware max).
  joint_speed_rad_s: 1.0

  # float, mm/s, default: 100.0; must be > 0.
  # Cartesian linear_move speed.
  linear_speed_mm_s: 100.0

  # float, deg^2, default: 1.0.
  # Mean-squared joint error below which a move counts as reached.
  reach_mse_threshold_deg2: 1.0

  # float, seconds, default: 10.0; must be > 0.
  # Timeout for joint/pose move completion waits.
  move_timeout_s: 10.0

  # list of 6 floats (deg), optional, default: unset.
  # Fallback IK seed for poses the controller cannot reach from the current
  # joint configuration (measured on the real arm for grasp poses). Unset =
  # only the current joint pose is tried. Each entry must be finite.
  # grasp_ik_seed_deg: [46.2, -20.6, -76.1, 0.0, -83.4, 76.2]

  # list of 6 floats (rad), optional, default: unset (no motion on exit).
  # On provider shutdown (Ctrl-C / `rbnx shutdown`), the six arm joints move
  # to this pose before the disconnect/power-off sequence — so the arm parks
  # instead of stopping wherever it was commanded to last. The gripper
  # primitive is stopped first (reverse manifest order) and releases a held
  # object before this move. Best-effort: bounded by move_timeout_s, failures
  # are logged and power-off proceeds. Skipped while motion_enabled is false.
  # shutdown_home_joints: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

  # float, Hz, default: 50.0.
  # joint_states / end_pose publish rate. Gripper state is not covered: it is
  # published by the separate jaka_gripper primitive through the standard
  # gripper/state contract, and arm feedback runs independently.
  state_publish_hz: 50.0

  # string, default: world.
  # Frame id written to the joint_states header. Must match the root link of
  # the deployment's whole-robot URDF (soma.yaml urdf.root_link).
  base_frame: world

  # map, optional. Overrides for the four ROS 2 topic names. Keys:
  # joint_states / joint_command / pos_command / end_pose.
  # topics: { joint_states: /jaka/joint_states }
