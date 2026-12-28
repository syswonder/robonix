# Pick / place / home

每次用户下达新任务时，先调用一次 `destinations()` 读取策略和地点。将返回的 `request_ids.pick`、`request_ids.place` 或 `request_ids.home` 作为相应动作的 `request_id`。该编号仅用于关联请求，**不能防止重复动作**。重复提交即使编号相同也可能再次执行，通信中断或结果不明时不要自动重发。

普通“抓取苹果”只调用一次 `pick`，省略 `profile_id`。先用 `destinations()` 读取 `profile_execution` 中所选方案的策略。`automatic_actions` 及 `invocation_policy` 仅描述默认方案。不得拆开重做技能负责的检测、规划、抓取和验证流程。

| 所选方案的 `execution.auto_place` | 一次 pick 成功意味着什么                                                                                         |
| --------------------------------- | ---------------------------------------------------------------------------------------------------------------- |
| false                             | 已抓住、撤离并抬升，持物停住。`result.holding=CONFIRMED`。                                                       |
| true                              | 已抓取、抬升、在 `default_place_destination` 释放，空手回位。`result.holding=RELEASED`。不要追加 place 或 home。 |

不能在单次调用中覆盖此开关。开启时，用户明确要求只持物、放到其他地点或不回位，必须先说明冲突并停下，不能先抓。关闭时可在同一个 sequence 中执行 pick、指定地点的 place、按需 home，由 Executor 等待每一步成功。不要在步骤间插入轮询或重复请求。

抓取和回位要求末端实测空载，手动和自动放置要求实测持物。用户单独张开夹爪后，只要末端已停稳且反馈确认空载，就能再次抓取或回位。不能把空载本身报告为放置成功。重启后不需要恢复历史任务，若仍持物，独立放置时请选用与实际负载和释放手型匹配的方案。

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
