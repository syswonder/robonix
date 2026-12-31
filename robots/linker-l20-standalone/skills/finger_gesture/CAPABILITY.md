---
description: Layout-agnostic hand gesture skill — show safe static gestures (open, fist, point, peace, three, four, thumbs_up, six, claw, relaxed), count 1..5 with immediate reopen between numbers, and perform a conservative finger-dance capability showcase by driving hand/move_finger with the standard (finger, type) groups read from hand/info.
---

# finger_gesture skill

Shows safe static gestures, counts 1..5, and performs a finger-dance capability showcase on any dexterous hand whose `hand/info` reports the five finger `bend` groups and the thumb `oppose` group. The skill never addresses axis names: it sends `(finger, type)` groups through `hand/move_finger`.

## MCP tools

### `show_gesture` (`robonix/skill/finger_gesture/show_gesture`)

- `gesture` (string, required): `open`/`paper`/`five`, `fist`/`rock`, `point`/`one`, `peace`/`scissors`/`victory`/`two`, `three`, `four`, `thumbs_up`/`thumb_up`/`like`, `six`/`shaka`/`phone`/`call_me`, `claw`/`half_grip`, `relaxed`/`rest`.
- `hold_s` (string, optional): seconds to hold the pose, empty = 2 s, capped at 10 s.
- Returns `ok=true` only after the pose was held and the hand reopened. Any bad argument, a missing hand provider or a failed RPC returns `ok=false` with a message; the hand is reopened on a best-effort basis in all cases.

### `count_to_five` (`robonix/skill/finger_gesture/count_to_five`)

- `hold_s` (string, optional): seconds to hold each number, empty = 2 s, capped at 10 s.
- Shows `point` (1), `peace` (2), `three` (3), `four` (4), `open` (5). After each number is held, the hand immediately returns to the open pose before the next number begins. Returns `ok=true` only after all five numbers complete and the hand is open; on failure it reports how many numbers completed and leaves the hand open.

### `finger_dance` (`robonix/skill/finger_gesture/finger_dance`)

- `duration_s` (string, optional): seconds to dance, empty = 3 s, capped at 30 s.
- Sends a conservative phased finger-wave frame every 0.1 s: finger bends 0..0.8 with per-finger phase offsets, thumb bend/opposition 0..0.3, and, when `hand/info` reports them, finger sway 0.38..0.62 (neutral 0.5) and thumb roll 0.4..0.6 (mid-travel 0.5 between its two end stops). On the L20 this animates all sixteen axes through eleven `(finger, type)` groups.
- Returns to the safe neutral pose (`rest_hand()`: required groups 0, available sway 0.5, available thumb roll 0.5) when done, failed, cancelled, or deactivated mid-dance. Returns `ok=true` only after the dance completes and the hand is neutral; on failure or cancellation it reports the completed/total step count.

## Layout requirement

At activation the skill reads `hand/info` and requires the groups `(thumb, oppose)`, `(thumb, bend)`, `(index, bend)`, `(middle, bend)`, `(ring, bend)`, `(pinky, bend)`. Static gestures address only these groups. Optional groups `(index|middle|ring|pinky, sway)` and `(thumb, other)` are animated by `finger_dance` only when reported; other extra groups are left untouched. A hand missing a required group is rejected at activation with the missing group named.
