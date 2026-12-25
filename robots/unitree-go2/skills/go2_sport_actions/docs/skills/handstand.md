---
description: "Unitree Go2 EDU. Enter a handstand in place, hold briefly and return to all fours."
---

# Unitree Go2 stationary handstand

Enter a handstand in place, hold briefly and return to all fours. The underlying SDK sequence is `HandStand(true) → HandStand(false)`. Use a compatible Go2 EDU firmware and a supervised setup.

Send only `request_id` to `robonix/skill/unitree_go2_handstand/execute`. Wait for terminal status and check the robot's posture before another action. Use `cancel` to request a stop.

[Chinese instructions](handstand-zh.md)
