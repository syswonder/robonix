# inspire_rh56 — Inspire RH56 dexterous-hand primitive (`inspire_hand`)

Modbus RTU provider for the Inspire Robots RH56 five-finger dexterous hand over USB serial (CH340, `/dev/ttyUSB0`, 115200 8N1, slave 1). Direct, non-ROS: the standard hand contracts are served over gRPC, including the two `topic_out` state contracts as server-streaming RPCs.

Shared Robonix primitive package in the monorepo; referenced from the deployment at [`robots/inspire-rh56-standalone`](../../../robots/inspire-rh56-standalone) via `path: ${ROBONIX_SOURCE_PATH}/primitives/hand/inspire_rh56`. Original standalone repository: [`syswonder/primitive-inspire-rh56-hand-rbnx`](https://github.com/syswonder/primitive-inspire-rh56-hand-rbnx).

## Capabilities (`robonix/primitive/hand/*`)

| Contract                   | Kind               | gRPC method                                      |
| -------------------------- | ------------------ | ------------------------------------------------ |
| `info`                     | rpc                | `GetHandInfo(Empty) -> GetHandInfo_Response`     |
| `get_state`                | rpc                | `GetHandState(Empty) -> GetHandState_Response`   |
| `move_finger`              | rpc                | `MoveFinger(MoveFinger_Request) -> {ok,message}` |
| `move_joint`               | rpc                | `MoveJoint(MoveJoint_Request) -> {ok,message}`   |
| `set_finger_speed_limits`  | rpc                | `SetFingerSpeedLimits(...)`                      |
| `set_finger_torque_limits` | rpc                | `SetFingerTorqueLimits(...)`                     |
| `set_joint_speed_limits`   | rpc                | `SetJointSpeedLimits(...)`                       |
| `set_joint_torque_limits`  | rpc                | `SetJointTorqueLimits(...)`                      |
| `state_joint`              | topic_out (stream) | `StateJoint(Empty) -> stream JointState`         |
| `state_finger`             | topic_out (stream) | `StateFinger(Empty) -> stream FingerState`       |

The shared lifecycle Driver (`robonix/lifecycle/driver`) is auto-provided by the framework and is intentionally not listed in `package_manifest.yaml`.

All values on the gRPC surface are normalized `[0,1]`. Invalid requests (empty, unknown/duplicate, non-finite, out of `[0,1]`, `finger=""`, type outside `{bend, sway, oppose, other}`, pair not provided) are **rejected** with `ok=false` and a reason — never clamped or coerced.

## Axis layout (`info` order)

| #   | name           | finger | type   | joint_index | HW slot (Modbus 6-vector) | default raw endpoints `[norm 0, norm 1]` |
| --- | -------------- | ------ | ------ | ----------- | ------------------------- | ---------------------------------------- |
| 1   | `thumb_bend`   | thumb  | bend   | 1           | 4                         | `[1000, 0]`                              |
| 2   | `thumb_rotate` | thumb  | oppose | 0           | 5                         | `[0, 1000]`                              |
| 3   | `index_bend`   | index  | bend   | 0           | 3                         | `[1000, 0]`                              |
| 4   | `middle_bend`  | middle | bend   | 0           | 2                         | `[1000, 0]`                              |
| 5   | `ring_bend`    | ring   | bend   | 0           | 1                         | `[1000, 0]`                              |
| 6   | `pinky_bend`   | pinky  | bend   | 0           | 0                         | `[1000, 0]`                              |

- `bend`: `0 = extended`, `1 = flexed` (RH56 ANGLE_SET raw `1000 = open`, `0 = flexed`).
- `oppose`: `0 = neutral`, `1 = full opposition`.
- The `info` order is the standard 6-axis finger convention (thumb bend, thumb oppose, index, middle, ring, pinky) so generic 6-axis hand skills can drive the hand without hardware-specific mapping.
- Finger-level mapping is 1:1 on this body: `(thumb,bend) → thumb_bend`, `(thumb,oppose) → thumb_rotate`, `(index|middle|ring|pinky,bend) → *_bend`. The code supports multi-axis `(finger,type)` pairs generically (all mapped axes receive the same normalized value; state reports their mean).

## Per-body limits & calibration

The normalized contract stays stable across bodies; raw register limits are configured per hand in the manifest config (documented in `config.spec`):

- `axis_angle_ranges` — per-axis `[raw_at_0, raw_at_1]` in `0..1000`:
  - restrict travel by shrinking the raw range (soft mechanical limits),
  - flip polarity by swapping endpoints (e.g. left hand / reversed thumb rotation),
  - override any default when a unit is calibrated differently.
- `max_force_g` (default 1000, `1..1000`) — raw FORCE_SET ceiling: contract torque limit `1.0 → max_force_g` grams.
- `max_speed_raw` (default 1000, `1..1000`) — raw SPEED_SET ceiling: contract speed limit `1.0 → max_speed_raw`.
- `init_force_g` (default 100, `null` disables) — conservative FORCE_SET ceiling written to all six axes at init (collision protection, no motion).
- `publish_rate_hz` (default 10) — ANGLE_ACT polling rate feeding both state streams.
- `port`, `baudrate`, `slave_id`, `read_timeout_s`.

**The defaults are RH56 manual values, verified on the right-hand unit for the five bend axes; `thumb_rotate` direction in particular must be confirmed per physical body and overridden via `axis_angle_ranges` if a body differs.** Keep the primitive's endpoints consistent with the deployment's `urdf/inspire_rh56_right.urdf` joint limits and `soma.yaml` components (`robots/inspire-rh56-standalone/`).

## Semantics

- `move_joint` / `move_finger`: overlays requested targets onto the last commanded normalized target vector (seeded from the current pose at init) and writes all six ANGLE_SET registers in one Modbus frame, so unlisted axes hold their current target. `ok=true` means accepted & dispatched (the Modbus write succeeded), not reached — observe `state_joint` / `state_finger`.
- `set_joint_*_limits` / `set_finger_*_limits`: validates, maps normalized values to raw registers, writes the 6-value register vector and only reports `ok=true` after the hand acknowledges the write. Unlisted axes keep their current raw values via a cached readback taken at init.
- `get_state`: read two fresh ANGLE_ACT samples ~0.1 s apart and ERROR registers directly from the hand; report normalized positions, `moving`, `faults`, and `contact_forces_valid=false` (this RH56 has no tactile sensors).
- `state_joint` / `state_finger`: poll ANGLE_ACT at `publish_rate_hz` on a background thread and stream normalized positions; `state_finger` reports the six mapped `(finger, type)` pairs.
- `on_init`: validates config, opens the serial port, reads ANGLE_ACT / FORCE_SET / SPEED_SET / ERROR (fails init if the hand does not answer), applies `init_force_g` if enabled, seeds targets from the current pose, starts polling. It never writes ANGLE_SET, so init does not move the hand.
- `on_shutdown`: stops polling and closes the serial port. It deliberately does **not** command any motion.

## Build & run

```bash
# From the Robonix repository root:
rbnx build -p primitives/hand/inspire_rh56
rbnx validate primitives/hand/inspire_rh56

# In a deployment manifest (e.g. robots/inspire-rh56-standalone/robonix_manifest.yaml):
#   primitive:
#     - name: inspire_hand
#       path: ${ROBONIX_SOURCE_PATH}/primitives/hand/inspire_rh56
#       config: { ... }

# Standalone single-package run against an already-running atlas (rbnx boot
# sets RBNX_INSTANCE_NAME from the manifest entry; standalone rbnx start
# needs it explicitly to match the provider id):
RBNX_INSTANCE_NAME=inspire_hand rbnx start -p primitives/hand/inspire_rh56 --endpoint 127.0.0.1:50051

# Hardware-free unit tests (uses the package venv created by build.sh):
(cd primitives/hand/inspire_rh56 && rbnx-build/venv/bin/python -m unittest discover -s tests -v)
```

`scripts/build.sh` creates a self-contained `rbnx-build/venv` with `uv` (`grpcio`, `grpcio-tools`, `protobuf`, `mcp`, `fastmcp`, `pyyaml`, `pyserial`; versions mirror `pylib/robonix-api/pyproject.toml`, TUNA mirror by default), runs `rbnx codegen --mcp -p <pkg>` with that interpreter, and verifies the generated gRPC stubs import. `scripts/start.sh` launches `python -m inspire_hand.main` with that venv and the generated codegen dirs on `PYTHONPATH`.

Requires `uv` on `PATH` and read/write access to the serial device (user in `dialout` or an ACL rule).

## Files

- `inspire_hand/main.py` — gRPC handlers, streaming generators, lifecycle.
- `inspire_hand/hand.py` — axis model, normalization, per-body limits, config validation, state cache, Modbus register I/O.
- `inspire_hand/modbus.py` — Modbus RTU CRC16 / FC03 / FC10 framing.
- `inspire_hand/validation.py` — contract-driven request validation.
- `config.spec` — every runtime config key with defaults and ranges.
- `tests/test_hand.py` — hardware-free unit tests.
