required:
  network_interface:
    type: string
    description: Explicit host interface connected to the A2 DDS network.
optional:
  state_topic:
    type: string
    default: rt/lf/sportmodestate
    description: Provisional A2 SDK2 state topic, verify on hardware.
  allow_motion:
    type: boolean
    default: false
    description: Reserved for a future guarded motion provider. This scaffold ignores it.
constraints:
  - This package only subscribes to A2 state and never sends commands.
  - Do not enable navigation or motion from this scaffold.
