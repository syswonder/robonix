---
description: Layout-agnostic hand gesture skill — show safe static gestures (open, fist, point, peace, three, thumbs_up, six, claw, relaxed) by driving hand/move_finger with the standard (finger, type) groups read from hand/info.
---

# finger_gesture skill

Shows one safe static gesture on any dexterous hand whose `hand/info` reports the five finger `bend` groups and the thumb `oppose` group, holds it, then returns the hand to open. The skill never addresses axis names: it sends `(finger, type)` groups through `hand/move_finger`.

## MCP tools

### `show_gesture` (`robonix/skill/finger_gesture/show_gesture`)

- `gesture` (string, required): `open`/`paper`, `fist`/`rock`, `point`/`one`, `peace`/`scissors`/`victory`/`two`, `three`, `thumbs_up`/`thumb_up`/`like`, `six`/`shaka`/`phone`/`call_me`, `claw`/`half_grip`, `relaxed`/`rest`.
- `hold_s` (string, optional): seconds to hold the pose, empty = 2 s, capped at 10 s.
- Returns `ok=true` only after the pose was held and the hand reopened. Any bad argument, a missing hand provider or a failed RPC returns `ok=false` with a message; the hand is reopened on a best-effort basis in all cases.

## Layout requirement

At activation the skill reads `hand/info` and requires the groups `(thumb, oppose)`, `(thumb, bend)`, `(index, bend)`, `(middle, bend)`, `(ring, bend)`, `(pinky, bend)`. Extra groups (`sway`, `other`) are left untouched. A hand missing one of these groups is rejected at activation with the missing group named.
