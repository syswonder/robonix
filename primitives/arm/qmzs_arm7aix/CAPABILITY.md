---
description: Control one 7-DoF ARM7AIX arm over U2CAN; joint/TCP feedback, joint and endpoint targets, and standard drive-state control.
---

# ARM7AIX arm primitive

This provider controls one 7-DoF ARM7AIX arm connected through a U2CAN serial adapter. Only POS_VEL joint motion is exposed. MIT zero-gravity mode, torque commands and teaching playback remain available only through the bundled Python SDK in `arm7aix/` and are not part of this primitive.

The primitive registers the standard Robonix arm contracts `joint_states`, `end_pose`, `joint_command`, `pos_command` and the `enable` RPC; it has no package-local contract definitions. It exposes no gripper or hand joint: `joint_states` contains exactly the seven arm joints. It also provides no action goal handles, no environment collision avoidance and no camera/perception integration.

## Feedback

- `robonix/primitive/arm/joint_states` publishes `sensor_msgs/JointState`. The joint names are the seven names configured in `config/arm7aix.yaml` (`kinematics.joint_names`, default `joint1` … `joint7`). `position` is in rad, `velocity` in rad/s and `effort` in Nm. Messages are published every `state_period_sec` (default 0.05 s, 20 Hz) with a host-time header stamp.
- `robonix/primitive/arm/end_pose` publishes `geometry_msgs/Pose`: the measured tool pose relative to the configured `pose_frame` (default `base_link`). Position is in m and the orientation quaternion is ordered xyzw. A `Pose` message has no frame field, so the reference frame is defined solely by `pose_frame`, which must equal `kinematics.base_link` in the SDK config. `end_pose` is computed from the same joint snapshot as the accompanying `joint_states` sample.

## Joint targets

`robonix/primitive/arm/joint_command` accepts a `sensor_msgs/JointState`. `name` must contain each of the seven configured joints exactly once (order is not significant), and `position` must provide one finite target angle in rad for each name. Only `position` is supported; `velocity` and `effort` must be empty.

Targets are validated against the per-joint limits in the SDK config before they are queued. A target outside `q_min`/`q_max` is rejected and logged with the joint name, target, boundary, allowed range and excess, and it neither moves the arm nor enables the drives. Accepted motion is planned and retimed under the SDK's per-joint velocity, acceleration and jerk limits. `joint_command_speed_rad_s` (default 0.5 rad/s) caps the planned joint speed; actual motion may be slower because of the other limits or the trajectory settling phase.

## Endpoint targets

`robonix/primitive/arm/pos_command` accepts a single `geometry_msgs/Pose` as one TCP target in the `pose_frame` frame (`base_link` by default). Position is in m; the quaternion is ordered xyzw and is normalised, while a zero-length or non-finite pose is rejected.

The controller starts from fresh joint feedback and solves the target with multi-start IK. A solution is accepted only when it converges within the SDK IK tolerances (0.002 m position, 0.015 rad rotation) and stays inside the joint limits; among the accepted solutions it prefers the smallest joint travel, the best joint-limit margin and the configuration farthest from a singularity. The selected joint target is then reached with a POS_VEL trajectory in **joint space**.

The default TCP translation speed limit is 0.15 m/s, set by `pos_command_linear_speed_m_s`. It is always additionally bounded by the SDK hard cap `motion.cartesian_velocity_m_s` (0.5 m/s). TCP linear acceleration and deceleration share the SDK limit `motion.cartesian_acceleration_m_s2` (currently 1.0 m/s²). The planner may lengthen the trajectory duration, without changing the joint path, so that the TCP and joint dynamic limits hold. After the motion it checks the endpoint TCP error against the SDK endpoint tolerances (0.01 m position, 0.05 rad orientation).

An unreachable target, an IK solve that does not converge, or a trajectory that violates the limits is rejected: the specific reason is logged and no trajectory is sent. Multi-start IK cannot guarantee that targets outside the workspace are reachable.

**This interface constrains the endpoint only.** It does not constrain the intermediate TCP path or the orientation angular velocity. Do not treat `pos_command` as a straight-line motion or as a high-rate servo interface. The provider has no environment obstacle map and provides no environment collision avoidance; verify the sweep volume is clear before moving. Self-collision checking is controlled independently by `kinematics.self_collision.enabled`, which defaults to `false`.

> The bundled SDK also implements Cartesian path motions (MoveL, MoveC, blended waypoints) with IK interval subdivision, solution selection by continuity, joint-limit margin and singularity ratio, adaptive damping, 7-DoF null-space optimisation and `motion.singularity_escape_enabled` (default on). Those motions are **not** exposed by this primitive; only the single-endpoint `pos_command` behaviour described above is reachable from Robonix. When used directly through the SDK, the singularity-escape transition moves the tool and does not check for obstacles, so confirm the swept volume first.

## Drive-state control

`robonix/primitive/arm/enable` is the canonical gRPC contract defined by `arm/srv/Enable.srv`. The request has one boolean, `enabled`; the response carries `ok` (the request was handled), `message` (a reason on rejection or failure), and `confirmed` (measured motor feedback agrees with the requested state). Robonix never reports `ok=true` or `confirmed=true` without a successful SDK transition and feedback check.

- `enabled=true` puts all seven drives into POS_VEL using their measured angles as the hold target. It does not create a new motion target or clear faults, but the mode transition may cause small position corrections. It is refused with `ok=false, confirmed=false` while a motion is active or a target is pending. The SDK also refuses enable when a fault is latched, fresh feedback is missing, a motor error is reported, the measured position is outside configured limits, or the current motor mode is unsupported; nothing is enabled in those cases.
- `enabled=false` clears the pending target(s), requests an abort of the active motion, then disables all seven drives. **Disabling removes motor holding torque, so the arm may fall under gravity; confirm mechanical support and site safety first.** This is not a hardware emergency stop. If the SDK cannot confirm the disable, the RPC returns `ok=false, confirmed=false`; the SDK preserves the hold intent where possible and latches a fault. Neither request clears or hides a fault.

Deactivation or shutdown of the primitive does not disable the arm: the current trajectory is stopped and position is held, but the drives remain enabled.

## Input-stream behaviour

`joint_command` and `pos_command` are target input streams. There is no action goal handle, per-command result, cancel handle or completion event. A valid target triggers the primitive's motion worker thread, which executes one finite planned motion at a time.

At most one target is executed and at most one newer target is kept pending. A message that arrives while the arm is moving replaces the pending target (it does not extend a queue), so a high-rate input cannot build an unbounded backlog and must not be used as a high-rate servo interface. Invalid, out-of-limit, unreachable or failed commands are written to the primitive log; callers must judge completion from joint feedback, not from the publish call. The planner's internal `wait=True` blocks only the local worker thread, not the external publisher.

Activation connects to the U2CAN adapter and starts reading feedback only. The first valid motion command automatically enables all seven drives in POS_VEL; a caller may instead call `enable(enabled=true)` first to control when the drives are energised. If activation cannot obtain fresh feedback from all seven motors within `feedback_timeout_sec` (default 2.0 s), activation fails and no motion command is accepted until the hardware is fixed and the primitive is activated again.

## Diagnostics and logging

When a measured joint position or an input target touches a configured limit, the log reports the joint name, angle, boundary, allowed range and excess. The primitive log is `rbnx-boot/logs/arm7aix_controller.log` for deployments started with `rbnx boot`.

The controller also logs SDK and motor faults, recording a change of fault state rather than repeating the same message every sample period. Coverage includes serial connect/read/write and feedback timeout, invalid feedback data, drive fault codes, unexpected disabling, measured joint limits, overspeed, following error, torque thresholds, temperature warning/critical temperature, and planning or command-execution failures. Damiao status codes are shown with the joint name, hex code and a recognisable cause; temperature log lines show the MOS/coil readings and the configured thresholds. The current feedback frame can report over-voltage/under-voltage protection codes but carries no bus-voltage value. Temperature thresholds come from `motor_temperature_warning_c` and `motor_temperature_critical_c` in `config/arm7aix.yaml`.
