# Seven named Go2 sport skills

[Chinese guide](README-zh.md) · [Shared runtime](../../services/runtime_service/README.md) · [Dedicated deployment](../../deploy/sport-actions/README.md)

Each named provider has its own `package_manifest.<action>.yaml`, namespace and `execute`, `status` and `cancel` operations. They share one runtime and one chassis owner. The [Mandarin definitions](go2_sport_actions/skills_zh.json) map each provider to a plan. A caller supplies a request ID. The runtime selects the dance variant once for that request.

| Skill                                                 | Behavior                                           |
| ----------------------------------------------------- | -------------------------------------------------- |
| [hello](docs/skills/hello.md)                         | Wave once                                          |
| [stretch](docs/skills/stretch.md)                     | Stretch once                                       |
| [new_year_greeting](docs/skills/new_year_greeting.md) | Perform the remote's New Year greeting             |
| [crouch](docs/skills/crouch.md)                       | Lie down and return to standing                    |
| [dance](docs/skills/dance.md)                         | Choose one of two configured dances                |
| [handstand](docs/skills/handstand.md)                 | Enter and exit in place                            |
| [handstand_walk](docs/skills/handstand_walk.md)       | Walk in the handstand for five seconds and recover |

## Build

Run from `robots/unitree-go2` in a prepared Robonix environment. The hardware daemon needs the external SDK checkout. For a registration-only check use the offline manifest without starting a daemon.

```bash
source scripts/env.sh
source scripts/unitree.sh
export GO2_ROBOT_DIR="$PWD"
export GO2_SKILL_DIR="$PWD/skills/go2_sport_actions"
bash "$GO2_SKILL_DIR/scripts/build_daemon.sh"
rbnx validate "$GO2_SKILL_DIR"
rbnx validate services/runtime_service
rbnx build -f skills/go2_sport_actions/examples/offline-seven-skills.yaml
```

## Offline checks

The tests use PyYAML and a TOML reader (`tomli` on Python 3.10, the standard library on Python 3.11 and later).

```bash
cd "$GO2_SKILL_DIR"
PYTHONPATH=".:$GO2_ROBOT_DIR/services:${PYTHONPATH:-}" python3 -m unittest discover -s tests -q
rbnx boot -f examples/offline-seven-skills.yaml
```

Once boot finishes, use a second terminal in the same environment to check Atlas. The runtime is active. The executor activates each initialized skill on demand. The catalog backend does not start the SDK daemon.

```bash
cd "$GO2_SKILL_DIR"
PYTHONPATH=".:rbnx-build/codegen/proto_gen:${PYTHONPATH:-}" python3 scripts/check_registration.py
rbnx shutdown -f examples/offline-seven-skills.yaml
```

See the [registration notes](docs/SEVEN_SKILLS-zh.md).

## Supervision

Only compatible Go2 EDU firmware can run these plans. An SDK acknowledgement cannot confirm a physical posture. Wait for a terminal result and observe the actual robot before the next request. Stop the sequence on failure or cancellation. Keep manual takeover available throughout. Historical observations in the source catalog refer to one robot and firmware version.
