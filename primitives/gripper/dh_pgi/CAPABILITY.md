---
description: DH PGI opening width in metres, contact, jaw motion and raw Modbus registers.
---

# DH PGI capabilities

The following gRPC interfaces use the `robonix/primitive/` prefix. The server binds to loopback.

## Standard capabilities

Use the [standalone configuration and client example](../../_shared/README.md#calling-a-capability) for a dedicated installation. Send an empty request for each read.

- `gripper/info` reports the configured clear gap endpoints. The Nova5 defaults are 0 to 0.080 m. The force range is unknown because the percentage setting does not establish force per face in newtons.
- `gripper/move` takes an absolute `opening_width_m` on a grid of 1000 intervals between the configured endpoints. Each movement sends one position target within the installation's `max_travel_raw` limit. With no explicit limit, standalone commands allow up to 20 ticks and managed tasks allow up to 1000. Set `relative_speed` to 0 to use the verified speed setpoint. The driver rejects no-ops, unrepresentable widths and speed overrides.
- `gripper/get_state` returns a fresh measurement and any lockout. A failed read returns `ok=false` without a cached state.
- `gripper/state` streams measurements with the acquisition start time in Unix time. Both state interfaces derive `opening_width_m` from the actual position, including when contact stops the jaws short of the target.

When initialization differs from 1 or the measured position exceeds 1000, `opening_width_valid` is false and both contact and motion remain `UNKNOWN`. Otherwise the PGI status maps to the following values.

| PGI status        | Contact     | Jaw motion |
| ----------------- | ----------- | ---------- |
| 0                 | UNKNOWN     | MOVING     |
| 1                 | NOT_HOLDING | STOPPED    |
| 2                 | HOLDING     | STOPPED    |
| 3 or unrecognized | UNKNOWN     | UNKNOWN    |

Each position write requires initialization 1, IO mode 0 and matching force and speed setpoints (20% and 1% by default). Closing requires status 1 and matching actual and target positions. Opening requires explicit permission. It also permits status 2 when the prior closing target is at or below the actual position.

`Move.ok` acknowledges an exact FC06 echo and the matching target register. The observer polls for up to five seconds. It requires stopped status 1 at the target or, during closing, status 2 sustained for at least 0.3 seconds with a total position span of at most two ticks and no sample below the closing target. Device contact alone cannot confirm a successful lift. The task must check contact and object retention separately.

With the default span and a 20 tick limit, a change from 0.040 m to 0.0384 m closes by 20 ticks. A request for 0.03832 m would close by 21 ticks and exceeds that limit. After acknowledgement, check fresh `get_state` or `state` readings for a valid gap, motion and contact. Wait for observation to complete before another command. Do not repeat a timed-out write or assume the requested gap was reached.

The PGI does not provide `gripper/grip`, `gripper/open` or `gripper/stop`. Canceling a call cannot halt a write that has already reached the device.

## DH PGI extension

`gripper/dh_pgi/prepare` takes the current PGI session ID. Managed tasks must also supply their task metadata. It requires motion and opening permission, IO mode 0 and idle, empty jaws at their target. With initialization status 0 it sends normal initialization (0x0100 = 1) once and waits for status 1. Initialization can move the jaws. It then applies any differences in force and speed from the installation and reads them back without saving to flash. A successful reply confirms initialization and both settings. Never retry an uncertain write.

`gripper/dh_pgi/status` returns the session ID, acquisition timestamp, raw registers and fault. Pass the session ID on subsequent reads to reject a changed session. The seven registers are read sequentially. Initialize, grip status, actual position and IO mode use 0x0200, 0x0201, 0x0202 and 0x0402. Force, target position and speed setpoints use 0x0101, 0x0103 and 0x0104.
