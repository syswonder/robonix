# SPDX-License-Identifier: MulanPSL-2.0
specVersion: 1
description: Dobot Nova arm with a V4 controller. Activation only checks the controller and its feedback.
required: [calibration_config, operation_dir]
properties:
  calibration_config:
    type: string
    description: Absolute installation JSON path with robot, tcp and motion settings. Keep machine settings outside Git.
  operation_dir:
    type: string
    description: Absolute private persistent directory shared by devices on this robot. Same host and user, mode 0700.
  host:
    type: string
    default: ""
    description: Controller address. Empty uses robot.host in the installation JSON. If both are set they must agree.
  port:
    type: integer
    minimum: 1
    maximum: 65535
    default: 29999
    description: V4 Dashboard port.
  feedback_port:
    type: integer
    minimum: 1
    maximum: 65535
    default: 30004
    description: V4 feedback port.
  expected_robot_type:
    type: integer
    minimum: 1
    maximum: 255
    default: 161
    description: Unsigned model code in each V4 feedback packet. Confirm the code for the installed arm.
  motion_enabled:
    type: boolean
    default: false
    description: Also requires explicit motion permission and a measured TCP in the installation JSON.
  speed_mm_s:
    type: integer
    minimum: 1
    maximum: 50
    description: Tool0 flange linear speed in mm/s. Defaults to motion.speed_mm_s in the installation JSON. Both must agree for motion.
  move_timeout_s:
    type: number
    minimum: 2
    maximum: 300
    description: Driver motion deadline in seconds. Overrides motion.timeout_s, default 100.
  stationarity:
    type: object
    description: Optional speed limits for the stationary feedback flag. Calibration windows belong to the calibration tool.
    properties:
      joint_speed_limit_deg_s: {type: number, default: 0.05, maximum: 0.05}
      linear_speed_limit_mm_s: {type: number, default: 0.1, maximum: 0.1}
      angular_speed_limit_raw: {type: number, default: 0.1, maximum: 0.1}
  require_task_owner:
    type: boolean
    default: true
    description: Require matching task, session and configuration metadata. Independent clients may opt out only when no task owns the device.
  joint_lower_rad:
    type: array
    items: {type: number}
    default: [-6.28, -3.14, -2.79, -6.28, -6.28, -6.28]
    description: Lower bounds for joints 1 to 6 in radians. Defaults are from the Nova5 URDF.
  joint_upper_rad:
    type: array
    items: {type: number}
    default: [6.28, 3.14, 2.79, 6.28, 6.28, 6.28]
    description: Upper bounds for joints 1 to 6 in radians. Verify for the installed model.
