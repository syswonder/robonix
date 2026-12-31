# LinkerHand L20 hand primitive

*[Chinese](./README_zh.md)*

`robonix.primitive.linkerbot.linker_hand_l20.hand` — Robonix primitive for the LinkerHand L20 sixteen-axis dexterous hand, served over gRPC on top of the official MIT-licensed `linkerbot-hand` SDK (classic CAN, 1 Mbit/s). One package drives both the left and the right hand: the `side` config selects one and the SDK verifies it on open.

## Capabilities

| Contract                                          | Transport | What it does                                    |
| ------------------------------------------------- | --------- | ----------------------------------------------- |
| `robonix/primitive/hand/info`                     | gRPC      | axis layout (`JointInfo[]`, 16 axes)            |
| `robonix/primitive/hand/move_joint`               | gRPC      | axis-level position control by name             |
| `robonix/primitive/hand/move_finger`              | gRPC      | finger-level position control by (finger, type) |
| `robonix/primitive/hand/get_state`                | gRPC      | fresh positions, motion flag and faults         |
| `robonix/primitive/hand/set_joint_speed_limits`   | gRPC      | per-axis speed ceilings                         |
| `robonix/primitive/hand/set_joint_torque_limits`  | gRPC      | per-axis current (torque) ceilings              |
| `robonix/primitive/hand/set_finger_speed_limits`  | gRPC      | per-finger speed ceilings                       |
| `robonix/primitive/hand/set_finger_torque_limits` | gRPC      | per-finger current (torque) ceilings            |
| `robonix/primitive/hand/state_joint`              | gRPC      | stream latest per-axis positions (poller)       |
| `robonix/primitive/hand/state_finger`             | gRPC      | stream latest per-finger positions by pair      |

The lifecycle contract (`robonix/lifecycle/driver`) is provided by the framework. All hand contracts are global contracts resolved from the robonix source tree.

## Connection and config

| Key               | Default   | Meaning                                                                              |
| ----------------- | --------- | ------------------------------------------------------------------------------------ |
| `side`            | `right`   | `left` or `right`; the SDK refuses an open when the hand reports the other side      |
| `can_iface`       | `can0`    | SocketCAN interface of the USB-CAN adapter                                           |
| `baudrate`        | `1000000` | fixed; L20 classic CAN runs at 1 Mbit/s only                                         |
| `publish_rate_hz` | `10.0`    | state stream poll rate for `state_joint` / `state_finger`                            |
| `speed`           | –         | optional 16-element normalized limits applied at init; values > 1 are divided by 255 |
| `torque`          | –         | optional 16-element normalized current/torque limits applied at init                 |

Environment fallbacks: `L20_HAND_SIDE`, `L20_HAND_CAN`, `L20_HAND_BAUD`.

Bring the interface up beforehand (`sudo ip link set can0 up type can bitrate 1000000`) or set `PREFLIGHT_SUDO_PASS` for the automatic bring-up attempt. Interface names are restricted to 1–15 characters of `[A-Za-z0-9_.-]`, `ip` invocations time out after 10 s, and an interface that is already up at the wrong bitrate is rejected instead of being reconfigured.

## Axis layout (SDK / firmware order)

| #   | Name             | Finger | Type   | Group behaviour                            |
| --- | ---------------- | ------ | ------ | ------------------------------------------ |
| 0   | `thumb_rotation` | thumb  | oppose | `(thumb, oppose)` — CMC yaw                |
| 1   | `thumb_roll`     | thumb  | other  | `(thumb, other)` — CMC roll                |
| 2   | `thumb_root`     | thumb  | bend   | `(thumb, bend)` — CMC pitch                |
| 3   | `thumb_tip`      | thumb  | bend   | `(thumb, bend)` — MCP flexion (+DIP mimic) |
| 4   | `index_abd`      | index  | sway   | `(index, sway)`                            |
| 5   | `index_root`     | index  | bend   | `(index, bend)`                            |
| 6   | `index_tip`      | index  | bend   | `(index, bend)`                            |
| 7   | `middle_abd`     | middle | sway   | `(middle, sway)`                           |
| 8   | `middle_root`    | middle | bend   | `(middle, bend)`                           |
| 9   | `middle_tip`     | middle | bend   | `(middle, bend)`                           |
| 10  | `ring_abd`       | ring   | sway   | `(ring, sway)`                             |
| 11  | `ring_root`      | ring   | bend   | `(ring, bend)`                             |
| 12  | `ring_tip`       | ring   | bend   | `(ring, bend)`                             |
| 13  | `pinky_abd`      | pinky  | sway   | `(pinky, sway)`                            |
| 14  | `pinky_root`     | pinky  | bend   | `(pinky, bend)`                            |
| 15  | `pinky_tip`      | pinky  | bend   | `(pinky, bend)`                            |

`move_finger` and `set_finger_*_limits` write one value to every axis of the addressed group and hold the rest: e.g. `(index, bend)` moves `index_root` and `index_tip` together, `(thumb, oppose)` moves `thumb_rotation` only.

## Units and polarity

Every value crossing gRPC is normalized to **[0, 1]**: position `1` = flexed/contracted, speed/torque `1` = max. Endpoints follow the hand contract: bend 0 = extended / 1 = flexed; sway 0 = toward pinky / 1 = toward thumb; oppose 0 = neutral / 1 = full opposition.

The vendor does not document raw position direction (its percent normalization is not a physical calibration), so per-axis polarity lives in `protocol.INVERTED_AXES`, calibrated on a right L20 only (firmware 1.0.18, 2026-12-29): the ten bend axes are inverted (raw 255 = extended, raw 0 = flexed) and the four sway axes follow the default (raw 255 = toward thumb). `thumb_rotation` (oppose) and `thumb_roll` (other) keep the uncalibrated default: raw 255 → position 1. A left hand may mirror the sway/oppose polarity; the backend logs a warning when opened with `side: left` until left-hand polarity is verified on hardware.

Limits note: L20 has no configured-limit readback (its speed/current queries return live values), so partial limit updates overlay a backend-side cache seeded at 0.78 and updated by `set_*_limits` and init config.

## State streams

`state_joint` and `state_finger` are gRPC server streams (`topic_out` mode contracts). After init starts a background poller at `publish_rate_hz`; each poll reads all 16 axis positions from the device and publishes the latest snapshot to a cache. Both streams wait for the next new snapshot and yield a `JointState` (per-axis `name`/`value`) or a `FingerState` (one entry per `(finger, type)` group, the mean of its axes). Poll errors are logged and the poller keeps retrying without killing the stream; the last good snapshot is never mistaken for a fresh reading. Active streams exit cleanly when `shutdown` clears the hand. `get_state` still performs its own fresh two-sample read for the motion flag.

## Safety

- `on_init` is read-only: it opens the SDK session (identity check), reads positions once to seed the target cache, applies only the configured speed/torque limits, and only then publishes the handle and starts the state poller — concurrent motion calls never see an unseeded target cache or missing startup limits.
- `on_shutdown` stops polling, closes the SDK session, and sends no position command; the hand holds its last target.
- `get_state` reports faults as per-axis decoded SDK fault codes (e.g. `pinky_tip: motor_rotor_lock`).

## Build and test

```sh
bash scripts/build.sh   # uv venv in rbnx-build/venv + rbnx codegen --mcp + linkerbot-hand SDK
bash scripts/test.sh    # no-hardware unit tests
```

Requires the public PyPI package `linkerbot-hand>=2.0.0,<3` (MIT).
