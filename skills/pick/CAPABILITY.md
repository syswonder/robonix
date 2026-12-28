# Pick / place / home

Bind object_detect_for_arm_provider_id, grasp_planning_provider_id, arm_manipulation_provider_id and end_effector_provider_id in the deployment. Detection remains an independently maintained external package. Supply matching workcell_path and profiles_path. Invalid grasp positions, missing calibration, stale feedback and uncertain motion stop the sequence. Never turn an ordinary detection box into a grasp coordinate. Grippers require info, open, grip and measured state. Hands require explicitly configured postures and a measurable holding criterion. An open stationary tool is required for pick and home. Confirmed holding is required for place.

Read destinations() before each new task and use its request_ids for correlation. IDs do not prevent repeated physical actions. Never automatically replay an uncertain request. With execution.auto_place=false, pick ends holding the object after retreat and lift. With auto_place=true, pick also releases at the configured destination and returns empty. Explain any conflict with the user request before starting. Standalone place does not return home.

- `pick(object_description, request_id, profile_id="")`: use the deployed pick sequence. A plain pick request never overrides the deployment policy.
- `place(destination, pose_json, request_id, profile_id="")`: confirmed hold required. Supply exactly one configured destination or explicit SI pose. Release, verify, optionally retreat. No implicit return.
- `home(request_id, pose_name)`: empty stationary tool only. No implicit release.
- `destinations()`: read the policy, locations, aliases, default_profile_id and available_profile_ids without movement. Omit profile_id for deployment defaults; place uses the held object's profile when available.
- `status(run_id)` and `cancel(run_id)`: Executor tracks the current operation only. An unqualified status returns the active task or IDLE. A new task or restart replaces the previous result. Use completed_steps and result_json to distinguish successful release from a failed return. Stop the sequence on failure, cancellation or an uncertain outcome.

Profiles select planar/RGB-D localization, geometric or fixed-pose planning, arbitrary configured approach/retreat segments, gripper or hand postures, feedback and optional vision verification, and bounded recovery. Hardware capabilities and model checks must satisfy the selected profile. Use only installed profiles and configured destination names; do not invent coordinates, depths, frame transforms, hand axes, force measurements or collision guarantees.

## Optional automatic arm enabling

`profiles.<id>.execution.auto_enable_arm` in grasp_profiles.yaml defaults to false. When true, pick uses fresh inspection: an already enabled/ready/stationary/fault-free arm skips both the preparation RPC and the enable primitive. A disabled arm may be enabled once through arm_manipulation.ensure_ready, only when stationary and fault-free. This happens before observation/motion, outside the recovery loop. Do not ask for a separate enable confirmation when the deployment has opted into this policy. Do not clear alarms, power on, leave drag mode, switch controller modes, or retry enabling automatically. Mid-task disable still terminates the task.

`arm_enable_timeout_s` defaults to 10 s (0.1..60). `arm_enable_attempted` reports this phase. Unknown acknowledgement/feedback yields OUTCOME_UNKNOWN; cancellation does not automatically disable an arm.

## Named motion and coordinated upgrade

Observe, explicit home and automatic home all delegate named-target interpretation, clearance planning and measured joint arrival to arm_manipulation. The motion service must advertise named_motion_constraints_supported=true via inspect; update both packages together.

Every named target requires joints_rad and uses measured joint arrival even when its Cartesian IK is singular. A required Cartesian clearance remains checked and executed first. The skill does not rebuild or bypass this route. Motion status phase is exposed as motion_phase in task status. Failed/unknown motion or unconfirmed stop prevents following segments. The native backend remains endpoint_only, not collision checked.
