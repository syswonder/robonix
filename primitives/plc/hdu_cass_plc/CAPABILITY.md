---
description: "Joint and Cartesian motion control for the CASS / CODESYS control cabinet: read measured pose, power on and enable, home, move to ACS or MCS targets; MCS targets outside the workspace are rejected before any frame is sent."
---

# PLC control cabinet primitive

The control cabinet is driven over a custom AA55 binary TCP framing (single connection, strictly synchronous per frame: send one frame → wait for the ACK with the same SEQ → only then send the next frame). **The ACK is sent only after the action completes**, so `move` / `home` are blocking calls; the axis group has arrived when they return.

This primitive describes only **what capabilities the control cabinet exposes** and makes no assumption about the robot's shape: the joint count comes from the manifest `config.dof`, and joint names are auto-generated as `J1..J<dof>`; the MCS dimension is fixed at 6 regardless of the robot. Changing the robot only changes the config, not the code.

## Transport

The `mode` of all five contracts is `rpc` (one request, one response). The same contract can be bound to different transports; this primitive declares:

| Contract    | gRPC | MCP |
| ----------- | :--: | :-: |
| `get_state` |  ✅  | ✅  |
| `move`      |  ✅  | ✅  |
| `home`      |  ✅  | ✅  |
| `power_on`  |  —   | ✅  |
| `power_off` |  —   | ✅  |

The MCP tool name is the last segment of the contract ID (`get_state` / `move` / `home` / `power_on` / `power_off`), derived by the framework from the contract ID and not overridable. On the model side (Pilot → Executor), only MCP capabilities are visible; deterministic clients use gRPC. **`power_on` / `power_off` are MCP-only**; calling them over gRPC will find no provider.

Transport does not change semantics: both transports sit on the same implementation, and the returned fields also come from the same `.srv`.

## Call sequence

On a real device, the first action must follow this order; skipping a step makes the PLC return `plc_status=4`:

```text
power_on  →  home  →  move(target)  →  …  →  power_off
```

- `power_on`: servo enable. **⚠ The brake releases at this moment; vertical axes may sag.** The ACK waits for the PLC's internal `powerDone`, up to 20 s, not an immediate reply.
- `home`: **axis group homing**, blocking until the PLC returns ACK. The homing target is determined by the PLC firmware constant `ARM1_tsHomePos` (`workcell.yaml` contains only the `tcp` / `workspace` sections). Make sure you have called `power_on` before homing; when not enabled the PLC returns `plc_status=4`.
- `move`: blocks until arrival. Upon reaching the target it drops the "homed" inference (see below).
- `power_off`: servo power-down. **⚠ Not an emergency stop**; after disabling, vertical axes may drop.

`get_state` is read-only and can be called at any time; when not enabled the PLC returns `plc_status=4`, which is the device explicitly answering "not enabled" — **the link is fine**.

## Coordinate systems

| `coord_system` | Meaning                                                                     | `position` length |
| -------------- | --------------------------------------------------------------------------- | ----------------- |
| `0` = ACS      | Joint angles, unit **degrees**, count = manifest `config.dof`               | Must be `dof`     |
| `1` = MCS      | x,y,z **mm** + rx,ry,rz **degrees**, base frame, Euler XYZ (`R = Rz·Ry·Rx`) | 3 or 6            |

When MCS gives only 3 values (x,y,z), the orientation rx,ry,rz are **zero-padded**. Note this differs from "keep the current orientation": to preserve the current orientation, call `get_state` first and copy the last three values back unchanged.

The on-wire payload is always **6-dimensional** (the PLC firmware parses 6 int32 values, both for ACS and MCS, which is a limitation of the existing protocol): the `dof` joints of ACS and the 3 translations of MCS are zero-padded to 6 before sending. The `get_state` return is likewise truncated to the logical dimension: ACS returns `dof` values, MCS returns 6.

**No unit conversion is done**: filling in the wrong unit will not raise an error, it will just go to the wrong place.

## Workspace

After validating the parameters and before sending a frame, `move` checks the Cartesian workspace once (the `workspace` section of the deployment repo's `config/workcell.yaml`):

- Closed interval `[min, max]`; equality with a bound is valid; `null` = that axis is unlimited.
- **Only MCS targets are checked.** This layer does no kinematics — forward and inverse kinematics both live in the PLC — so ACS (joint angle) targets are passed through as-is and judged by the PLC's joint limits.
- Out of bounds returns `transport_error=12`, `plc_status=-1`, `elapsed_s=0`; the axis group does not move, and the violating axes are written into `limit_detail` (e.g. `z=-260.000 not in [-200.000, 1270.000]`).
- When MCS gives only 3 components, those 3 orientation axes do not participate in the check.

The concrete box values live in the deployment repo's `config/workcell.yaml`; this primitive provides no static description contract, and when `move` is rejected it writes the violating axes and intervals into `limit_detail`.

## Status fields

The `powered` / `homed` values of `get_state` are **inferred values**, not reported by the PLC (the protocol has neither quantity):

- `powered`: true after a successful `power_on`; reset to false on a successful `power_off`, on a link-level failure, or when the PLC returns `status=4` (for any command).
- `homed`: true after a successful `home`; reset to false on a successful `move`, re-enable, a successful `power_off`, a broken link, or when the PLC returns `status=4`. Everything resets to false after a process restart — it guarantees only "what this process knows", not the device's history.

To confirm "can it move right now", use `get_state`'s `valid` + `plc_status`, not just `powered`.

## Error interpretation

The two dimensions must not be confused:

- `transport_ok=false` → the message was not delivered. `transport_error` explains why (see below); in this case `plc_status` is always `-1`.
- `transport_ok=true` and `plc_status≠0` → the PLC received it but rejected it.

| `transport_error` | Meaning                                 | Where to check                                                     |
| ----------------- | --------------------------------------- | ------------------------------------------------------------------ |
| 1                 | Connection failed / channel invalidated | Control cabinet power, IP, whitelist, PLC needs power-cycle reset  |
| 2                 | Send failed                             | Connection closed by the peer                                      |
| 3                 | Timeout waiting for ACK                 | Action time exceeded the estimate                                  |
| 4                 | Malformed reply                         | Firmware and protocol version mismatch                             |
| 5                 | Queue timeout (busy)                    | Too many concurrent commands on the same control cabinet           |
| 6                 | Target not in whitelist                 | `workcell.yaml`'s `tcp.allowed_hosts`                              |
| 7                 | Invalid parameter (**no frame sent**)   | Wrong length, coordinate system out of range, NaN, all-zero target |
| 11                | Semantic layer not initialized          | `on_init` failed                                                   |
| 12                | **Outside workspace** (no frame sent)   | `workcell.yaml`'s `workspace`; see `limit_detail` for details      |

| `plc_status` | Meaning                                                             |
| ------------ | ------------------------------------------------------------------- |
| 0            | OK                                                                  |
| 1            | Invalid parameter (TYPE/SYS mismatch, LEN too short)                |
| 2            | Motion error (`plc_err` is the motion block's `ErrorID`)            |
| 3            | Unknown command                                                     |
| 4            | Not enabled / not ready (any action before `power_on` returns this) |
| 5            | Internal PLC wait timeout (20 s for power-on, 120 s for motion)     |

`plc_status=2` means "link is fine, device explicitly reports an error"; `plc_status=4` usually just means power-on has not happened yet.

## Known limitations

1. **No STOP**. The protocol has no stop command code; after `move` is sent the software side cannot abort it. Emergency stop must use an independent hardwired circuit; `power_off` is a disable, not an emergency stop.
2. **No speed parameter**. Speed is determined by PLC-side constants and cannot be changed.
3. **PLC is single-connection**. It serves only one command at a time; concurrent requests are queued within the process (`queue_timeout_s`). Disconnecting must use the `0x0A` handshake; after a timeout or a bare disconnect the PLC may remain stuck on the old session, manifesting as "connects, never replies to frames", and can only be recovered by a power cycle.
4. **Joint travel is not checked here**. Out-of-range is returned by the PLC as `plc_status=2`; locally only the Cartesian workspace of MCS targets is checked.
5. **All-zero targets are rejected by default**. Empty requests constructed by an agent are naturally all-zero; allowing them would mean "one sentence sends the axis group rushing back to zero". `home` is not a substitute: it runs the PLC's native HOME sequence to a PLC-defined pose. To explicitly move to all-zero joint angles, turn off `reject_zero_target` in config.
