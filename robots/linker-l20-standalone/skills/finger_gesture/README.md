# finger_gesture

Layout-agnostic Robonix skill for showing safe static gestures on a dexterous hand. It owns `robonix/skill/finger_gesture/show_gesture` and is a pure consumer of the standard hand contracts: it discovers `hand/info` and `hand/move_finger` through atlas, reads the hand's `(finger, type)` groups at activation, and never touches the CAN bus or addresses axis names.

## Why this skill exists

The reusable six-axis hand skills (`syswonder/skill-hand-pose-rbnx`, `syswonder/skill-hand-gesture-rbnx`) map gestures onto six named axes (`thumb_bend`, `thumb_rotate`, `index`, ...) by substring matching. The LinkerHand L20 reports sixteen axes, so those skills either reject the layout (a duplicated canonical role) or mis-map roles. This skill uses only the contract-standard `(finger, type)` groups — `bend` on the five fingers plus `thumb oppose` — so the same gestures run on any hand primitive that reports them, including the L20.

## Capability surface

| Contract                                     | Mode | Transport | Handler                                                                                       |
| -------------------------------------------- | ---- | --------- | --------------------------------------------------------------------------------------------- |
| `robonix/skill/finger_gesture/show_gesture`  | rpc  | MCP       | `show_gesture(gesture, hold_s)` — move to a safe static pose, hold, return to open            |
| `robonix/skill/finger_gesture/count_to_five` | rpc  | MCP       | `count_to_five(hold_s)` — test skill counting 1 2 3 4 5, reopening the hand after each number |

Consumes (via atlas, `depends:`):

- `robonix/primitive/hand/info` — layout discovery at activation;
- `robonix/primitive/hand/move_finger` — one RPC per pose and one to reopen.

## Gestures

`open`/`paper`/`five`, `fist`/`rock`, `point`/`one`, `peace`/`scissors`/`victory`/`two`, `three`, `four`, `thumbs_up`/`thumb_up`/`like`, `six`/`shaka`/`phone`/`call_me`, `claw`/`half_grip`, `relaxed`/`rest`. Values are normalized `[0, 1]` per the hand contract (`bend` 0 = extended, 1 = flexed; `oppose` 0 = neutral, 1 = full opposition). Poses are conservative: thumbnail opposition stays neutral and finger bends stay at or below 0.8.

`count_to_five` is a hardware test skill: it shows `point` (1), `peace` (2), `three` (3), `four` (4), then `open` (5), calling `open_hand()` immediately after each number's hold so the hand resets before the next number begins. `hold_s` is per number and defaults to 2 s.

`hold_s` defaults to 2 s and is capped at 10 s. The handler blocks until the pose has been held and the hand has been reopened; `ok=true` is returned only then.

## Layout requirement

`hand/info` must report `(thumb, oppose)`, `(thumb, bend)`, `(index, bend)`, `(middle, bend)`, `(ring, bend)`, `(pinky, bend)`. Anything else (`sway`, `other`) is ignored and holds position.

## Activation, safety and failures

- `rbnx boot` leaves the skill INACTIVE; the executor activates it on the first MCP call. Activation connects the primitive and validates the layout; if the primitive is not online yet, activation defers and is retried.
- `on_deactivate` reopens the hand before dropping the handle; `on_shutdown` only closes channels and never commands motion.
- A primitive rejection or RPC failure raises out of the adapter; the handler reopens the hand in a `finally` block and returns `ok=false` with the error.

## Build and test

```sh
bash scripts/build.sh   # uv venv + rbnx codegen --mcp + import smoke test
bash scripts/test.sh    # no-hardware unit tests with fake primitive
```

The skill is referenced from `robots/linker-l20-standalone/robonix_manifest.yaml` with a package-local `path: ./skills/finger_gesture`.
