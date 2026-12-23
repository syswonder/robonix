# Unitree Go2 named sport skills

The deployment registers `hello`, `stretch`, `new_year_greeting`, `crouch`, `dance`, `handstand` and `handstand_walk` as separate providers from one package. Each provider accepts a request ID and delegates its configured action to the shared runtime. The runtime owns the chassis and selects the dance variant.

Request only the current action. Inspect status and verify the physical posture before another request. Use cancel to request a stop. An accepted request does not certify physical completion. See the [skill guide](README.md) and [Mandarin definitions](go2_sport_actions/skills_zh.json).
