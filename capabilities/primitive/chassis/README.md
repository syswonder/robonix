# Chassis feedback and control

`robonix/primitive/chassis/status` publishes `std_msgs/msg/String` JSON. The chassis owns device codes and state interpretation. Use one provider for status, gait requests and operator controls.

- `gait`: measured `flat`, `stairs` or `unknown`. A survey may observe `flat` even when motion is not authorized. `supported_gaits` lists the supported route labels.
- `motion_feedback_age_s`: nonnegative measurement age in seconds or null if unavailable. Consumers include elapsed time since receipt. Missing or stale measurements cannot confirm a request.
- `ready_for_gait_change`, `gait_output_enabled` and `ready` are separate booleans. The last means motion is permitted by the chassis, not that all navigation checks have passed.
- `control_mode`, `posture`, `blocked_reasons` and optional `diagnostics` describe feedback. Vendor values belong only in diagnostics. `manual_controls` lists the allowed values per action (`mode`, `gait`, `posture`); absent or empty lists mean no control.

`gait_in` v2 consumes a semantic ROS String (`flat` or `stairs`) after measured standstill. This replaces the package-local v1 UInt32 endpoint. Upgrade both endpoints together; do not connect old code publishers. Confirm by fresh measured state, not by delivery.

Operator-only gRPC calls `set_mode` (`regular`, `navigation`), `set_gait` (`flat`, `stairs`) and `set_posture` (`stand`, `crouch`) return `confirmed` and `detail`. The operator client must exclude running tasks and calibration. Keep the provider local. These are not model-facing calls.

`diagnostics` emits a JSON snapshot with `stamp_s` and an array of active `faults` (`category`, `severity`, `resources`, optional vendor fields). A missing snapshot is not an empty snapshot. It does not grant motion permission.
