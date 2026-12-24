# Instance config for the LinkerHand O6 hand primitive (documentation, not a schema).
# Unknown keys are rejected at INIT. Every key also falls back to an environment
# variable; see README.md for the full mapping.
config:
  # Transport selection, default: auto.
  #   can         — direct SocketCAN via python-can (O6 or BeingBeyond D1 hand)
  #   rs485       — USB/serial RS485 adapter speaking Modbus RTU (pymodbus)
  #   jaka_rs485  — O6 on the JAKA controller end RS485 channel, reached
  #                 through another provider's robonix/primitive/jaka/rs485
  # Auto order: rs485 if modbus_port/port is set, else jaka_rs485 if
  # arm_provider_id is set, else can.
  transport: can

  # string, right | left, default: right. Selects the Modbus slave / CAN id
  # (right=0x27, left=0x28). Env: O6_HAND_TYPE / D1_HAND_TYPE.
  hand_type: right

  # string, default: can0. SocketCAN interface for transport: can.
  # Env: O6_HAND_CAN / D1_HAND_CAN.
  can_iface: can0
  can_channel: ""                # alias for can_iface

  # string, default: empty. Serial device for transport: rs485 (e.g.
  # /dev/ttyUSB0 or a /dev/serial/by-id/... symlink). Env: O6_HAND_PORT.
  modbus_port: ""
  port: ""                       # alias for modbus_port
  slave_id: 39                   # Modbus slave id; defaults to hand_type (0x27 right, 0x28 left)

  # string, default: empty. Provider id of the arm exposing
  # robonix/primitive/jaka/rs485, required for transport: jaka_rs485.
  arm_provider_id: ""
  rs485_chn: 1                   # JAKA controller RS485 channel (1 = end RS485L)

  # int, default: 1000000 for can, 115200 for rs485 / jaka_rs485.
  baudrate: 1000000

  # Optional six-element normalized [0,1] limits applied at init. Values > 1
  # are treated as firmware 0..255 and divided by 255.
  # speed: [0.8, 0.8, 0.8, 0.8, 0.8, 0.8]
  # torque: [0.8, 0.8, 0.8, 0.8, 0.8, 0.8]
