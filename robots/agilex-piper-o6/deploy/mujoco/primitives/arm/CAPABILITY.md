---
description: Control the simulated Piper arm with LinkerHand O6 dexterous hand.
---

# Piper + LinkerHand arm

Joint commands use `sensor_msgs/JointState` with joint names:

- `joint1` … `joint6` — arm, radians, limits per MJCF (joint2 ∈ [0, 3.14], joint3 ∈ [-2.697, 0], others symmetric)
- `rh_thumb_cmc_yaw` [0, 1.36], `rh_thumb_cmc_pitch` [0, 0.58], `rh_{index,middle,ring,pinky}_mcp_pitch` [0, 1.6] — fingers, 0 = open

Coupled joints (`*_dip`, `rh_thumb_ip`) are not commandable; they follow their driver via equality constraints (0.89× / 1.86×). Commands to them are ignored.

Cartesian `pos_command` uses the `rh_hand_base_link` pose in the `base_link` frame; there is no onboard IK — decompose to joint commands upstream.

Feedback arrives on `joint_states` (all 17 joints, sim-stamped) and `end_pose`. Joint limits are enforced by the simulator's position actuators.
