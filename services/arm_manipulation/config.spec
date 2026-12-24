config:
  arm_state_max_age_s: 2.0  # (0, 10] seconds; standard arm acquisition time
  motion_state_path: rbnx-boot/motion/requests.json
  arm_provider_id: arm
  workcell_path: config/manipulation/workcell.yaml

# workcell_path points to deployment-owned named_poses and optional joint_tolerance_rad
# (default 0.00872664626 rad, range 0.00001..0.2). Named entries must reference
# ready or contain joints_rad; joint_names is optional.
