# Optional chassis controls

`robonix/primitive/chassis/status` is a ROS String carrying JSON. `gait` is measured (`flat`, `stairs` or `unknown`); `supported_gaits` is a list of supported route labels. `motion_feedback_age_s` is the age of the measurement in seconds; null means unavailable. `ready` refers to motion permission, distinct from `ready_for_gait_change` and `gait_output_enabled`. Hardware codes may be retained in `diagnostics` only.

`manual_controls` lists supported values per action: `mode` (`regular`, `navigation`), `gait` (`flat`, `stairs`) and `posture` (e.g. `stand`, `crouch`). Omitted actions provide no controls. Scene also checks that the selected provider offers the corresponding gRPC capability. `set_mode` and `set_gait` take `value` and return `confirmed` with `detail`; posture uses the existing `robonix/primitive/quadruped/posture` contract. Confirm actual feedback, not just dispatch. Restrict operator controls to authorized local deployments.

`gait_in` v2 accepts a ROS String (`flat` or `stairs`) only after standstill. Replace both ends of the previous package-local UInt32 contract together. Wait for fresh measured feedback to confirm a switch.

`diagnostics` publishes JSON with `stamp_s` and the measured `faults` array. Each fault gives its `category`, `severity` and `resources`; raw vendor fields are optional. Missing reports do not prove that faults cleared. Diagnostics never authorize motion.
