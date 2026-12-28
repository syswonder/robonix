# Instance config for the jodell_gripper primitive (documentation, not a schema).
# Unknown keys are rejected at INIT.
config:
  model: RG75-300                # RG75-300 | RG52-050; sets the reported grip-force range

  # Required. Two measured [device position, clear width between the
  # fingertips in m] pairs for the fingertips actually fitted. Positions run
  # 0 (open) to 255 (closed); the manual gives a linear relation between them.
  # Measure with a caliper after `move`-ing to each position. The values
  # below are placeholders.
  width_calibration:
    - [0, 0.075]
    - [200, 0.016]

  port: /dev/ttyUSB0             # USB-RS485 adapter; prefer /dev/serial/by-id/... when it exists
  baud: 115200                   # 9600 | 19200 | 38400 | 57600 | 115200
  slave: 9                       # Modbus address (factory default 9)
  reply_timeout_s: 0.3
  rate_hz: 10                    # state polling rate, (1, 50]; also feeds the gripper's 1 s comms watchdog

  force: 48                      # default force byte (0..255) when a request passes relative_effort = 0
  speed: 64                      # default speed byte (0..255) when a request passes relative_speed = 0

  # Activation sweeps the jaws fully open and closed. With false the primitive
  # refuses to activate an unactivated gripper instead of sweeping it.
  activate_on_start: false
  topic_prefix: /jodell_gripper  # state topic: <prefix>/state
