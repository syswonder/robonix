# TG-9801 gripper capability notes (`primitives/gripper/tg9801`)

TG-9801 adaptive gripper on the JAKA Mini controller's end RS485L channel. Provider ID is the deploy instance `name` (default `jaka_gripper`).

## Hardware access and deployment order

The **arm primitive** in this repository at `${ROBONIX_SOURCE_PATH}/primitives/arm/jaka_mini` (provider `config.arm_provider_id`, default `jaka_arm`) owns the controller's single jkrc session and serves the internal `robonix/primitive/jaka/rs485` gRPC transport (ops: `configure`, `clear_signals`, `write`, `read_register`; JSON request/response envelope). This primitive calls that transport for every register read and frame write; the arm package is a runtime dependency, not a build dependency.

- `jaka_arm` must be **active before** this primitive activates: list `jaka_arm` first in the deployment manifest. Its activation powers on and enables the controller.
- Soma stops packages in reverse manifest order, so `jaka_gripper` shuts down first and releases a held object before `jaka_arm` homes and powers off.
- `jaka_arm` serializes RS485 access with `_lock` + `_bus_lock` and the single-entry signal protocol, so `motion_active` no longer suppresses register reads while an arm motion is active; the gripper state loop keeps refreshing at ~1.0 Hz during a move. The underlying transport still keeps an optional `motion_active` gate for callers that need it.
- `jaka_arm`'s RS485 transport owns the global signal table and stays on the single-entry protocol (RC 1.7.2); this primitive only sends one register read at a time.

## Frames, units and metadata

- `opening_width_m` is the measured **two-finger gap** in metres, from the device's position register (0x0008) normalized between its own open/close endpoints; the TG-9801 stroke is 0-0.098 m.
- `opening_width_valid=false` when that register could not be read; the last value is never republished as if it were fresh.
- `grasp_state` and `motion_state` both come from the device holding-state register (0x0006): 0 idle, 1 moving, 2 holding (firmly held), 3 slip-monitoring (slip detection, anti-slip detection with automatic force increase). 2 and 3 map to `HOLDING`; 0 and 1 to `NOT_HOLDING`. Standard `SLIPPING` is never emitted because state 3 does not confirm a slip. A failed read is `UNKNOWN` for both, never inferred from jaw travel or a command acknowledgement.
- Measured on this hardware: an empty `grip` reports 1 (moving) while the firmware keeps the closing force applied even after the jaws stop; `open` returns it to 0. `motion_state` is the device's report, not a settle or arrival detector.
- `stamp` / `sampled_at_unix_s` is the start of the acquisition round, not the publication instant.

## Command semantics

- `grip` / `open` accept `relative_speed`: `0` selects `config.gripper_speed`, `(0,1]` maps onto the device's 200-1500 range. The closing force is a device-wide setting (`config.gripper_force`, 0-100) applied once at activation; per-command `relative_effort > 0` is rejected.
- `grip` accepts the adaptive form only; `expected_object_width_valid=true` is rejected because width-targeted closing would need move-style motion.
- `info` reports the 0-0.098 m width range and both speed flags while advertising `grip_effort_configurable=false`, `gripping_force_range_valid=false`, `grip_with_expected_object_width_supported=false` and `move_speed_configurable=false`.
- `grip` / `open` return `ok=true` on dispatch, not on arrival or contact.
- Both are rejected with `ok=false` while `config.motion_enabled` is false; `info` and feedback remain available.

## Shutdown

On `CMD_SHUTDOWN` the state loop stops, then (if `motion_enabled` is true and the arm transport is reachable) the primitive sends an open command at `config.gripper_speed` so a held object is released before `jaka_arm` powers off. The release is best-effort and logged; failures do not block shutdown.
