# SPDX-License-Identifier: MulanPSL-2.0
specVersion: 1
description: DH PGI on an exclusive Modbus RTU line. Activation only reads registers.
required: [serial_port, operation_dir, calibration_config]
properties:
  serial_port:
    type: string
    description: Absolute serial device path. Use a stable by-id path on a dedicated line.
  baudrate:
    type: integer
    enum: [9600, 19200, 38400, 57600, 115200]
    description: Serial line speed in baud. Defaults to 115200.
  slave_id:
    type: integer
    minimum: 1
    maximum: 247
    description: Modbus RTU address. Defaults to 1.
  force_setpoint_percent:
    type: integer
    minimum: 20
    maximum: 100
    description: Force setpoint in percent applied by prepare. Defaults to 20.
  speed_setpoint_percent:
    type: integer
    minimum: 1
    maximum: 100
    description: Speed setpoint in percent applied by prepare. Defaults to 1.
  min_opening_width_m:
    type: number
    minimum: 0
    maximum: 0.079
    description: Measured clear gap at position 0, in metres. Defaults to 0.
  max_opening_width_m:
    type: number
    minimum: 0.001
    maximum: 0.080
    description: Measured clear gap at position 1000, in metres. Defaults to 0.080. Minimum span is 0.001 m.
  operation_dir:
    type: string
    description: Private persistent directory (0700). Cooperating devices and tasks must share it on one host.
  calibration_config:
    type: string
    description: Absolute path to the shared installation JSON or dedicated PGI permission file with optional max_travel_raw.
  motion_enabled:
    type: boolean
    default: false
    description: Permit guarded position commands and preparation after installation checks.
  enable_opening:
    type: boolean
    default: false
    description: Permit opening commands and preparation, which can move the jaws.
  require_task_owner:
    type: boolean
    default: true
    description: Require matching task, session and configuration metadata. Independent clients may opt out only when no task owns the device.
