# Runtime config accepted by the Inspire Robots RH56 dexterous-hand primitive.
#
# This file documents the mapping passed as this package's `config:` value in
# robonix_manifest.yaml. It is documentation for deployers and tooling; the
# provider parses and validates every value in its own code (on_init fails
# with a descriptive Err on invalid config).

config:
  # string, default: /dev/ttyUSB0.
  # CH340 USB serial device of the RH56 hand. The user running the primitive
  # must have read/write permission (dialout group or an ACL). Init fails if
  # the port cannot be opened or the hand does not answer a register read.
  port: /dev/ttyUSB0

  # int, default: 115200.
  # Modbus RTU baud rate. The RH56 series runs fixed 115200 8N1; do not change
  # unless the hand's BAUD register was reconfigured.
  baudrate: 115200

  # int, default: 1; range 1..247.
  # Modbus RTU slave address of the hand (HAND_ID register).
  slave_id: 1

  # float, seconds, default: 0.5; range 0.05..5.0.
  # Timeout for a single Modbus request/response transaction during init and
  # control writes.
  read_timeout_s: 0.5

  # float, Hz, default: 10.0; range 0.1..100.0.
  # Polling rate of ANGLE_ACT used to feed the state_joint / state_finger
  # gRPC streams. Each poll is one read of 6 registers on the shared serial bus.
  publish_rate_hz: 10.0

  # int or null, grams, default: 100.
  # Force ceiling applied to all six FORCE_SET registers during on_init
  # (conservative collision protection; RH56 FORCE_SET is 0..1000 g per axis).
  # Must be within 0..max_force_g. Set null (YAML `null` / `~`) to leave the
  # hand's current FORCE_SET untouched at init.
  init_force_g: 100

  # int, grams, default: 1000; range 1..1000.
  # Upper bound for the normalized torque-limit mapping: contract value 1.0 →
  # FORCE_SET = max_force_g grams (value 0.0 → 0 g). Lower this for weaker hand
  # variants or to impose a tighter body-level grip-force envelope.
  max_force_g: 1000

  # int, raw register units, default: 1000; range 1..1000.
  # Raw SPEED_SET value corresponding to normalized speed limit 1.0
  # (contract value 0.0 → 0). RH56 SPEED_SET is 0..1000.
  max_speed_raw: 1000

  # mapping, optional.
  # Per-axis raw ANGLE_SET endpoints [value_at_norm_0, value_at_norm_1].
  # The hand contract's normalized axis values live in [0,1]; these endpoints
  # define the raw ANGLE_SET (0..1000, -1 reserved for "hold") each normalized
  # endpoint maps to. This is the per-body/per-hand calibration hook:
  #   - limits travel by shrinking the raw range (soft mechanical limits),
  #   - flips polarity by swapping the two values (e.g. left hand / reversed
  #     thumb rotation),
  #   - keeps the hand contract's 0/1 semantics stable across bodies.
  # Defaults:
  #   thumb_bend, index_bend, middle_bend, ring_bend, pinky_bend: [1000, 0]
  #     (0 = extended/open, 1 = flexed/closed; ANGLE_SET 1000 = open, 0 = flexed)
  #   thumb_rotate: [0, 1000]
  #     (0 = neutral, 1 = full opposition; verify direction on the physical
  #      unit and swap if needed)
  # Each axis value must be a 2-item list of integers in 0..1000, distinct.
  # Example:
  # axis_angle_ranges:
  #   thumb_rotate: [1000, 0]
  #   index_bend: [900, 100]
  axis_angle_ranges: {}
