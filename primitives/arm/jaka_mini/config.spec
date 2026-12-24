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

  # string, default: jaka_sdk.
  # SDK account used for the gRPC login when `sdk_password` is non-empty.
  sdk_user: jaka_sdk

  # string, default: "".
  # SDK password for the controller gRPC session. Non-empty selects
  # login(1, sdk_user, sdk_password); the extended-IO SDK calls only exist on
  # a gRPC session. Leave empty to keep the legacy login() session (default
  # backward-compatible behavior for the fixed-base JAKA Mini deployment).
  # Keep site passwords in the machine-local deployment manifest, never here.
  sdk_password: ""

  # string, default: jakazu7admin.
  # App account used to start the controller's extended-IO Modbus slave
  # automatically when it is down at connect time.
  web_user: jakazu7admin

  # string, default: "".
  # App password for `web_user`. Empty disables automatic extended-IO slave
  # recovery (see extio_autostart). Keep site passwords out of committed files.
  web_password: ""

  # int, default: 1.
  # Extended-IO submodule id of the Modbus slave that backs the gripper's
  # analog channels (Coboπ settings -> hardware & communication -> Modbus).
  extio_submodule_id: 1

  # bool, default: false.
  # When `sdk_password` is non-empty and the extended-IO slave is down at
  # connect time, log into the App, capture control, start the slave, hand
  # control back to Remote, and wait for it before enable_robot(). Failure
  # raises a connect error. Has no effect on a legacy (empty password) session.
  extio_autostart: false

  # float, seconds, default: 10.0; must be > 0.
  # How long connect() waits for an automatically started extended-IO slave to
  # report running.
  extio_start_timeout_s: 10.0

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
