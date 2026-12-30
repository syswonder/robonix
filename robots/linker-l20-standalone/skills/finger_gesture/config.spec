# Runtime config accepted by the finger_gesture skill.
#
# This file documents the mapping passed as this package's `config:` value in
# robonix_manifest.yaml. The skill has NO tunable config — the gesture name,
# hold duration and dance duration are per-call MCP arguments, and the pose
# vectors and dance bounds are fixed (conservative) in
# finger_gesture/poses.py and finger_gesture/dance.py. Pass an empty
# `config: {}`.

config: {}
