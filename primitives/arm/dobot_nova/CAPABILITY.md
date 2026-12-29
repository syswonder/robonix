---
description: Measured Dobot Nova TCP and joint states, Cartesian targets and continuous flange feedback over gRPC.
---

# Dobot Nova arm

All four capabilities use the `robonix/primitive/arm/` prefix. User0 and Tool0 must be identity frames. TCP poses use `base_link`, metres and an xyzw unit quaternion. The arm exposes no hand commands.

## Standard capabilities

Use the [standalone configuration and client example](../../_shared/README.md#calling-a-capability) for a dedicated installation. The package provides three standard arm capabilities. It does not expose `move_pose`, `move_joints`, `joint_command`, `solve_ik` or `stop`. A client that requires any of those contracts needs another provider.

- `end_pose` streams the measured TCP pose at up to 20 Hz.
- `joint_states` streams `joint1` through `joint6` in radians and radians per second at up to 20 Hz. Effort is empty. The header timestamp stays zero because the controller clock has no verified Unix epoch mapping.
- `pos_command` accepts one TCP pose per stream. Close the sending side to submit. The response waits for the matching queue ID, actual target pose and three consecutive idle checks. The arm checks for competing operations once the sender closes the stream. Reactivation invalidates open streams. See the [motion and ownership requirements](README.md#exclusive-access-and-recovery).

For either read stream, pass an empty request. For `pos_command`, pass an iterable containing exactly one Pose to `Channel.call`. A successful call returns `google.protobuf.Empty` after arrival checks. An RPC error or timeout does not establish the final pose. Check the device before issuing another command.

## Dobot Nova extension

`dobot_nova/status` provides read-only flange feedback through `GetStatus`. Use `after_sequence=-1` to start. Pass the returned `session_id` and last sequence to read every newer sample. An empty list means no new packet. A session change, history overflow, invalid packet or stale feedback invalidates the observation window.

Each sample includes the raw controller timestamp, host monotonic receive time in seconds, flange XYZ in millimetres and fixed XYZ angles in degrees, controller mode, enable flag and error flag. Compare receive times only on the same host.

`capture_idle` reports an idle controller with no reported activity or fault. `stationary` also requires a matching enable state and all measured speeds within the default [command limits](README.md#command-checks). Neither flag alone authorizes motion.

Set `include_joints=true` to request `joint_position_deg` and `joint_speed_deg_s` in joint order and `tcp_linear_mm_s` in Tool0 XYZ order. Treat missing vectors as unavailable. Ordinary TCP and joint stream readers need no status request. The driver performs its own [stop checks](README.md#command-checks) regardless of the client's request fields.

`busy` reports local arm activity. A nonempty `fault` reports a lockout. The arm continues to serve valid feedback while a motion is running or a fault is latched. Neither field grants motion permission.
