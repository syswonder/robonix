config:
  # string, default: jaka_arm.
  # Provider id of the JAKA arm primitive that owns the controller's single
  # jkrc session and serves robonix/primitive/jaka/rs485. The arm primitive
  # must be deployed before this one and must stay active while the gripper is
  # used; this primitive never opens its own jkrc connection.
  arm_provider_id: jaka_arm

  # bool, default: false. SAFETY GATE.
  # When false, the gripper grip/open services and MCP tools are rejected with
  # ok=false; only feedback and gripper/info remain available. Boot read-only
  # first, verify feedback, then enable motion. Keep this aligned with
  # jaka_arm.motion_enabled: shutdown only releases the jaws while this gate is
  # true, while jaka_arm may still home under its own gate.
  motion_enabled: false

  # int, 0..100, default: 50.
  # TG-9801 target grip force (adaptive mode), applied once at activation. The
  # device has no per-face newton rating, so the standard gripper/grip contract
  # rejects a per-command relative_effort; change the force here instead.
  gripper_force: 50

  # int, 200..1500, default: 1100.
  # TG-9801 adaptive grip/release speed, used when relative_speed = 0 and for
  # the release sent on shutdown.
  gripper_speed: 1100

  # map, optional. Override for the gripper ROS 2 state topic.
  # topics: { gripper_state: /jaka/gripper/state }

  # map, optional. Overrides for the three gripper ROS 2 service names. Keys:
  # info / grip / open.
  # services: { grip: /jaka/gripper/grip }
