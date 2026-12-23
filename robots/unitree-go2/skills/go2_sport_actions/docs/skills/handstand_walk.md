---
description: "Unitree Go2 EDU. Enter a handstand, walk forward at 0.06 m/s for five seconds, stop and return to all fours."
---

# Unitree Go2 walking handstand

Enter a handstand, walk forward at 0.06 m/s for five seconds, stop and return to all fours. The underlying SDK sequence is `HandStand + Move + StopMove + HandStand(false)`. Use a compatible Go2 EDU firmware and a supervised setup.

Send only `request_id` to `robonix/skill/unitree_go2_handstand_walk/execute`. Wait for terminal status and check the robot's posture before another action. Use `cancel` to request a stop.

[Chinese instructions](handstand_walk-zh.md)
