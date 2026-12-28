---
description: Two-finger servo gripper; open, close on an object, move to a width, stop, and report whether it holds something.
---

# Gripper (jodell_gripper)

- `open`: open to the widest calibrated width.
- `grip`: close until the jaws stop on an object or close fully. It does not take an expected object width.
- `move`: go to an absolute clear width in metres, within `info`'s range.
- `stop`: halt the jaws where they are.
- `info`: width range, grip-force range, and which settings are configurable.
- `state`: measured width, `grasp_state` and `motion_state`.

Every command only dispatches. Watch `state` until `motion_state` is STOPPED, then read `grasp_state`: HOLDING means the jaws stopped on an object. NOT_HOLDING means they reached their target without one, but a very thin object may not register, so it is not proof the jaws are empty.
