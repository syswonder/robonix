---
description: "Unitree Go2 EDU. Choose one of the two configured dances at random. The caller supplies no dance number."
---

# Unitree Go2 dance

Choose one of the two configured dances at random. The caller supplies no dance number. The SDK runs either `Dance1` or `Dance2`. Use a compatible Go2 EDU firmware and a supervised setup.

Send only `request_id` to `robonix/skill/unitree_go2_dance/execute`. Wait for terminal status and check the robot's posture before another action. Use `cancel` to request a stop.

[Chinese instructions](dance-zh.md)
