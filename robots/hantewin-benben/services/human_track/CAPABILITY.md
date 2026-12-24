---
description: Turn-to-face-person follow — YOLO person tracking drives angular-only /cmd_vel commands to center the tracked person in the image.
---

# Human-track follow capability

Provider ID: `human_track`. Namespace: `robonix/service/human_track`.

Turns the robot to face the tracked person: a YOLO person detector finds
people, a single-target tracker acquires the largest (nearest) box when no
target is locked and keeps following that person afterward, and a
proportional controller publishes `geometry_msgs/Twist` with **only**
`angular.z` non-zero so the target's center drifts to the image center.
Linear velocity is always zero — this service turns in place, it does
**not** move forward or keep a distance.

## Capabilities

- `robonix/service/human_track/driver` — lifecycle. `rbnx boot` calls
  `Driver(CMD_INIT, config_json)`; the handler resolves inputs, loads the
  detector, and starts the follow loop.
- `robonix/service/human_track/track` — `enable` / `disable` / `status`
  (gRPC + MCP). `status` reports whether following is enabled, whether a
  target is currently in view, the latest target-center x (pixels), and the
  last commanded angular velocity.

## Inputs (consumed, discovered via Atlas)

- `robonix/primitive/camera/rgb` → `sensor_msgs/Image` (rgb8 or bgr8).
- `robonix/primitive/chassis/twist_in` → `geometry_msgs/Twist` (default
  `/cmd_vel` when the chassis primitive is absent or not yet online).
- `robonix/primitive/chassis/odom` → `nav_msgs/Odometry` (optional; enables
  the angular-velocity inner loop and settle/brake state machine; open-loop
  fallback when absent or stale).

Both bindings can be overridden per deployment with `topic_remap` or pinned
to a specific provider with `provider_ids` (see `config.spec`).

The C++ node publishes to the intermediate topic `/track_cmd_vel` (by default);
the Python bridge subscribes to it and forwards `angular.z` to the real
chassis `cmd_vel`.

## Behaviour

- On `Driver(CMD_INIT)` the service resolves the RGB, twist-in and optional
  odom topics, starts the standalone C++ TensorRT node (which subscribes RGB
  and odom directly) and subscribes to `/track_cmd_vel` to relay Twist
  commands to the real cmd_vel.
- The C++ node processes each new RGB frame: detect persons (COCO class 0)
  with the TensorRT FP16 engine, then update the single-target tracker — when
  no target is locked it acquires the largest (by area) box; once locked it
  follows the nearest box within ±(search_ratio × width) of the last center,
  EMA-smoothed (alpha) so the center does not jump between people; after
  `lose_frames` consecutive misses it re-acquires the largest box. The outer
  visual loop computes `wz_ref = -angular_gain * (center_x - width/2) /
  (width/2)` clamped to `max_angular_z` (deadband around image center gives 0).
- Twist commands are published at a fixed `control_hz` (default 50 Hz) while
  enabled, independent of the camera/detection frame rate.
- With odom available, an inner PI loop (clamped output, integral limit and
  anti-windup) makes measured `odom.twist.angular.z` track `wz_ref`, absorbing
  variable chassis start latency, deadzone and slip. When `wz_ref` enters the
  deadband, the node actively brakes (`-brake_gain * odom.angular.z` clamped)
  until measured |odom.angular.z| stays below `stop_omega` for `settle_cycles`
  ticks (event-driven stop, no fixed T_start/T_stop constants). If odom is
  missing or stale, it falls back to open-loop `cmd = wz_ref`.
- The published angular command is low-pass filtered (`cmd_tau_s`, default
  0.10 s). Malformed frames / transient detection failures are ignored and
  hold the previous target; only a gap longer than `target_timeout_s` leads
  to a smoothed ramp to zero. `disable`/shutdown still zero immediately.
- No person in view, a disabled state, or a stale camera frame all publish a
  zero Twist (the robot holds still, it does not coast on the last command).
- When disabled the C++ node skips image conversion and inference entirely
  and cancels the control timer; it publishes one zero Twist on the
  transition. If the C++ node exits unexpectedly the Python bridge publishes
  a zero Twist (fail-safe).
- The default assumes a forward-facing, non-mirrored camera where image-right
  equals robot-right. If the robot turns the wrong way, set `invert_turn`.

## Safety

This service is a low-level turn loop only. It has no obstacle avoidance, no
distance keeping, and no navigation. It is intended to be gated by a higher
level (navigation / skill) that decides when it is safe to turn in place.
