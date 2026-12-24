# Instance config accepted by d1_arm's on_init; it parses and validates every
# value (falling back to the matching D1_ARM_* environment variable for `dev`).
# Unknown keys are ignored. init fails with a locateable error on violation.
config:
  # string, default: /dev/ttyUSB0 (env: D1_ARM_DEV).
  # Serial device of the head-arm link. Prefer a stable /dev/serial/by-id/...
  # path; verify the actual device before deploy.
  # Fails init when empty or, at activate, when the device cannot be opened.
  dev: /dev/ttyUSB0

  # int, baud, default: 1000000; must be > 0.
  # Serial bitrate; must match the head-arm controller firmware.
  # Fails init when <= 0 ("invalid serial configuration").
  baudrate: 1000000

  # string, filesystem path, default: "" (env: D1_EDU_URDF is NOT read here;
  # empty selects the URDF shipped with the installed EDU SDK).
  # URDF used for joint limits and IK/FK. Expanded and resolved to an absolute
  # path; init fails when the file does not exist, or when the model does not
  # contain exactly 2 head and 6 arm joints with valid finite limits.
  urdf_path: ""

  # float, rad/s, default: 0.3; must be finite and > 0.
  # Default joint speed for move_joint/move_pose streaming.
  default_vel_rad: 0.3

  # float, rad/s^2, default: 0.3; must be finite and > 0.
  # Default joint acceleration for move_joint/move_pose streaming.
  default_acc_rad: 0.3

  # float, rad/s, default: 0.3490658504 (20 deg/s); must be finite and > 0.
  # Speed of the single start-up activation move only.
  activate_vel_rad: 0.3490658504

  # float, rad/s^2, default: 0.3490658504 (20 deg/s^2); must be finite and > 0.
  # Acceleration of the single start-up activation move only.
  activate_acc_rad: 0.3490658504

  # float, metres, default: 0.01; must be finite and > 0.
  # Position tolerance enforced by the FK re-check after IK for move_pose.
  ik_pos_tol: 0.01

  # float, radians, default: 0.1; must be finite and > 0.
  # Orientation tolerance enforced by the FK re-check after IK for move_pose.
  ik_rot_tol: 0.1

  # float, seconds, default: 10.0; must be finite and > 0.
  # Blocking timeout of set_head while waiting for the head to settle.
  wait_timeout_s: 10.0

  # float, degrees, default: 2.0; must be finite and > 0.
  # Per-joint position tolerance of the arrival check.
  pos_tol_deg: 2.0

  # float, deg/s, default: 5.0; must be finite and > 0.
  # Per-joint speed tolerance of the arrival check.
  vel_tol_deg_s: 5.0
