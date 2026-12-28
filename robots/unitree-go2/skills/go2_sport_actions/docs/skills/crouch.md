---
description: "Unitree Go2 EDU. Lie down, then stand back up automatically."
---

# Unitree Go2 lie down and stand

Lie down, then stand back up automatically. The underlying SDK sequence is `StandDown → StandUp`. Use a compatible Go2 EDU firmware and a supervised setup.

Send only `request_id` to `robonix/skill/unitree_go2_crouch/execute`. Wait for terminal status and check the robot's posture before another action. Use `cancel` to request a stop.

[Chinese instructions](crouch-zh.md)
