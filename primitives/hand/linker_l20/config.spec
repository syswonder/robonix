specVersion: 1
description: LinkerHand L20 hand primitive instance config (classic CAN over SocketCAN via the linkerbot-hand SDK).
properties:
  side:
    type: string
    enum: [right, left]
    default: right
    description: >-
      Which hand this instance drives. The SDK verifies the reported hand side
      on OPEN and refuses a mismatch. Environment fallback: L20_HAND_SIDE.
  can_iface:
    type: string
    default: can0
    description: SocketCAN interface of the USB-CAN adapter. Environment fallback L20_HAND_CAN.
  baudrate:
    type: integer
    enum: [1000000]
    default: 1000000
    description: >-
      Bus bitrate. L20 classic CAN is fixed at 1 Mbit/s. Environment fallback
      L20_HAND_BAUD.
  publish_rate_hz:
    type: number
    minimum: 0.1
    default: 10.0
    description: >-
      State stream poll rate for state_joint / state_finger. The background
      poller reads all 16 axis positions at this rate and streams publish the
      latest cached snapshot.
  speed:
    type: array
    items: {type: number, minimum: 0, maximum: 255}
    description: >-
      Optional 16-element speed limits applied at init, in axis order (see
      info). Values are normalized [0,1] (1 = fastest); values above 1 are
      treated as raw firmware 0..255 and divided by 255.
  torque:
    type: array
    items: {type: number, minimum: 0, maximum: 255}
    description: >-
      Optional 16-element current/torque limits applied at init, in axis
      order. Values are normalized [0,1] (1 = max); values above 1 are
      treated as raw firmware 0..255 and divided by 255.
