# finger_gesture

Layout-agnostic Robonix skill for showing safe static gestures, counting 1–5, and performing a finger-dance capability showcase on a dexterous hand. It owns `robonix/skill/finger_gesture/show_gesture`, `robonix/skill/finger_gesture/count_to_five` and `robonix/skill/finger_gesture/finger_dance`, and is a pure consumer of the standard hand contracts: it discovers `hand/info` and `hand/move_finger` through atlas, reads the hand's `(finger, type)` groups at activation, and never touches the CAN bus or addresses axis names.

## Why this skill exists

The reusable six-axis hand skills (`syswonder/skill-hand-pose-rbnx`, `syswonder/skill-hand-gesture-rbnx`) map gestures onto six named axes (`thumb_bend`, `thumb_rotate`, `index`, ...) by substring matching. The LinkerHand L20 reports sixteen axes, so those skills either reject the layout (a duplicated canonical role) or mis-map roles. This skill uses only the contract-standard `(finger, type)` groups — `bend` on the five fingers plus `thumb oppose` — so the same gestures run on any hand primitive that reports them, including the L20.

## Capability surface

| Contract                                     | Mode | Transport | Handler                                                                                       |
| -------------------------------------------- | ---- | --------- | --------------------------------------------------------------------------------------------- |
| `robonix/skill/finger_gesture/show_gesture`  | rpc  | MCP       | `show_gesture(gesture, hold_s)` — move to a safe static pose, hold, return to open            |
| `robonix/skill/finger_gesture/count_to_five` | rpc  | MCP       | `count_to_five(hold_s)` — test skill counting 1 2 3 4 5, reopening the hand after each number |
| `robonix/skill/finger_gesture/finger_dance`  | rpc  | MCP       | `finger_dance(duration_s)` — rhythmic finger-dance capability showcase, then return to rest   |

Consumes (via atlas, `depends:`):

- `robonix/primitive/hand/info` — layout discovery at activation;
- `robonix/primitive/hand/move_finger` — one RPC per pose, dance frame, and reopen.

## Gestures

`open`/`paper`/`five`, `fist`/`rock`, `point`/`one`, `peace`/`scissors`/`victory`/`two`, `three`, `four`, `thumbs_up`/`thumb_up`/`like`, `six`/`shaka`/`phone`/`call_me`, `claw`/`half_grip`, `relaxed`/`rest`. Values are normalized `[0, 1]` per the hand contract (`bend` 0 = extended, 1 = flexed; `oppose` 0 = neutral, 1 = full opposition). Poses are conservative: thumb opposition stays neutral and finger bends stay at or below 0.8.

`count_to_five` is a hardware test skill: it shows `point` (1), `peace` (2), `three` (3), `four` (4), then `open` (5), calling `open_hand()` immediately after each number's hold so the hand resets before the next number begins. `hold_s` is per number and defaults to 2 s.

`hold_s` defaults to 2 s and is capped at 10 s. The handler blocks until the pose has been held and the hand has been reopened; `ok=true` is returned only then.

## Finger dance

`finger_dance(duration_s)` runs a conservative, phased sine-wave dance: the four finger bends oscillate 0..0.8 with a per-finger phase offset (a rolling wave), the thumb bend and thumb opposition move 0..0.3, and when `hand/info` reports them, the four finger sway groups oscillate around the neutral 0.5 within 0.38..0.62 and the thumb roll `(thumb, other)` group moves within 0.4..0.6 around its mid-travel 0.5 (the contract defines 0 and 1 as its two end stops). On the sixteen-axis LinkerHand L20 those eleven `(finger, type)` groups cover all sixteen actuator axes, so the tool doubles as a full capability showcase; on a standard six-axis hand it uses only the required bend/oppose groups and still works.

One `move_finger` frame is sent every 0.1 s (the wave period is 2 s). `duration_s` defaults to 3 s and is capped at 30 s. When the dance completes, fails, is cancelled, or is deactivated mid-dance, `rest_hand()` returns the hand to the safe neutral pose: required bend/oppose groups at 0, available sway groups at 0.5, and an available thumb roll group at 0.5. Static gestures still call `open_hand()`, which moves only the required groups to 0 and leaves optional groups untouched. The handler blocks until the dance has finished and the hand is neutral again; `ok=true` is returned only then.

## Layout requirement

`hand/info` must report `(thumb, oppose)`, `(thumb, bend)`, `(index, bend)`, `(middle, bend)`, `(ring, bend)`, `(pinky, bend)`. Static gestures address only these groups; optional groups (`(index|middle|ring|pinky, sway)` and `(thumb, other)`) are used by `finger_dance` only when reported, and any other extra group is left untouched.

## Activation, safety and failures

- `rbnx boot` leaves the skill INACTIVE; the executor activates it on the first MCP call. Activation connects the primitive and validates the layout; if the primitive is not online yet, activation defers and is retried.
- `on_deactivate` interrupts any in-flight hold or dance, reopens the hand before dropping the handle; `on_shutdown` interrupts the wait and only closes channels (no motion).
- A primitive rejection or RPC failure raises out of the adapter; the handler reopens/restores the hand in a `finally` block and returns `ok=false` with the error. An error during `open_hand()` / `rest_hand()` never masks the original motion error.

## Build and test

```sh
bash scripts/build.sh   # uv venv + rbnx codegen --mcp + import smoke test
bash scripts/test.sh    # no-hardware unit tests with fake primitive
```

The skill is referenced from `robots/linker-l20-standalone/robonix_manifest.yaml` with a package-local `path: ./skills/finger_gesture`.
