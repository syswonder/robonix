# Runtime config accepted by the D1 dexterous-hand primitive.
#
# This file documents the mapping passed as this package's `config:` value in
# robonix_manifest.yaml. It is documentation for deployers and tooling; the
# provider continues to parse and validate the values in its own code
# (each key also falls back to the matching D1_HAND_* env var).

config:
  # string, right | left, default: right (env: D1_HAND_TYPE).
  # Which physical hand this instance drives. Selects the axis sign / mapping
  # inside the DexHand SDK.
  hand_type: right

  # string, default: can0 (env: D1_HAND_CAN).
  # CAN network interface the hand is wired to. Unless bring_can_up brings it
  # up first, the DexHand SDK tries to at activate and needs root, a terminal
  # for sudo, or PREFLIGHT_SUDO_PASS.
  can_iface: can0

  # bool, default: false (env: D1_HAND_BRING_CAN_UP=1).
  # init checks can_iface: a DOWN interface is set to the CAN type at
  # `baudrate` and brought up; one that is already up at another bitrate or in
  # BUS-OFF is left alone and init fails. The two commands run as root, or as
  # `sudo -n` (never prompts), so a non-root deployment needs a passwordless
  # sudo rule for `/usr/sbin/ip link set dev <iface> type can bitrate <baudrate>`
  # and `/usr/sbin/ip link set dev <iface> up`.
  bring_can_up: false

  # string, default: empty (env: D1_HAND_CAN_DRIVER).
  # Kernel module to `modprobe` when can_iface does not exist yet (the driver
  # was not loaded after a boot or USB plug-in). Needs the module installed
  # under /lib/modules and, for a non-root deployment, a passwordless sudo rule
  # for `/usr/sbin/modprobe <name>`. Empty: a missing interface fails init.
  can_driver: ""

  # int, default: 1000000 (env: D1_HAND_BAUD).
  # CAN bitrate for the hand link. Must match the hand controller firmware.
  baudrate: 1000000

  # seconds, (0, 1], default 0.08; env: D1_HAND_TACTILE_TIMEOUT.
  # SDK wait while holding the shared CAN lock; not an end-to-end RPC deadline.
  tactile_timeout_s: 0.08

  # seconds, (0, 60], default 0.2; env: D1_HAND_TACTILE_MAX_AGE.
  # Fresh data must also have a newer timestamp generated after this read began.
  tactile_max_age_s: 0.2

