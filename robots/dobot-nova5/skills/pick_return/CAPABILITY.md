---
description: Pick and hold the configured Nova5 box, place it back, or return the empty arm home.
---

# Nova5 pick, place and home

Choose one action at a time. Wait for that action to succeed before requesting the next.

- `pick` accepts `target: box` with a stationary, empty gripper and the full jaw travel clear. It prepares the PGI, locates the box with wrist RGB, checks clearance, confirms contact and verifies the configured lift. Initialization can move the jaws before the configured force and speed take effect. Supervise the load until placement.
- `place` accepts `{}` after a successful pick. It returns the box to its recorded position, opens the gripper, retreats to the configured clearance and checks placement. After a failed placement, a new user request requires the original grasp record and matching live pose and contact.
- `home` accepts `{}` as a separate request when the arm is stationary, the gripper is empty and fully open, and the return route has sufficient clearance.

Each action returns a `run_id`. Executor uses that ID with the action's `/status` and `/cancel`. `SUCCEEDED` applies to that action alone. After failure, report the log and wait for a new user request. New requests use live arm and gripper feedback. If the load or controller state is uncertain, request physical inspection. Never retry, advance to another action, release the object or reset the journal automatically.
