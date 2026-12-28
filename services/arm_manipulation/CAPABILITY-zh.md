# robonix.service.arm_manipulation

规划、校验并执行命名位、关节和笛卡尔运动。原生后端只声称端点检查；模型后端按采样路径检查并发送时间化关节轨迹。

MCP 服务契约前缀：`robonix/service/manipulation/`，版本 2。直接传递 IDL 字段，不使用 request_json。公共结果字段 ok、error_code、message；ok 表示调用成功，不代替运动完成证据。

| 方法             | 请求和结果                                                           |
| ---------------- | -------------------------------------------------------------------- |
| `inspect`        | [Inspect.srv](capabilities/lib/arm_motion/srv/Inspect.srv)           |
| `ensure_ready`   | [EnsureReady.srv](capabilities/lib/arm_motion/srv/EnsureReady.srv)   |
| `plan_motion`    | [PlanMotion.srv](capabilities/lib/arm_motion/srv/PlanMotion.srv)     |
| `move_to_pose`   | [MoveToPose.srv](capabilities/lib/arm_motion/srv/MoveToPose.srv)     |
| `move_to_named`  | [MoveToNamed.srv](capabilities/lib/arm_motion/srv/MoveToNamed.srv)   |
| `move_to_joints` | [MoveToJoints.srv](capabilities/lib/arm_motion/srv/MoveToJoints.srv) |
| `status`         | [Status.srv](capabilities/lib/arm_motion/srv/Status.srv)             |
| `cancel`         | [Cancel.srv](capabilities/lib/arm_motion/srv/Cancel.srv)             |
| `stop`           | [Stop.srv](capabilities/lib/arm_motion/srv/Stop.srv)                 |

inspect、ensure_ready 不发位移命令；ensure_ready 只在明确允许且未使能时尝试使能。plan_motion 返回 plan_id 和逐项检查证据。move_to_pose 带 plan_id 与 segment_index 按顺序消耗计划；move_to_named 只执行示教关节目标，必要时先做笛卡尔直线抬升。move_to_joints 接受关节目标。三个运动入口要求 request_id 和 deadline_unix_s。status 只查 operation_id，cancel 针对该任务，stop 针对设备。只有 SUCCEEDED 且 outcome=CONFIRMED 才表示实测完成。

通过 `arm_provider_id` 绑定 [arm](https://github.com/syswonder/robot-dobot-nova2/tree/main/primitives/nova2_arm) 的 info、get_state、stop，按需使用 enable。仅调用标准机械臂 gRPC 接口。原生后端必须提供 move_pose、move_joints、solve_ik，两个运动动作均需 status 和 cancel。模型模式使用 execute_trajectory 及其 status、cancel。`workcell.yaml` 的 `robot_model` 指定 `format: urdf` 和 `tip_link` 或 `format: mjcf` 和 `tool_site`，`path` 相对于部署根目录。核对关节顺序、工具与工位碰撞几何后才可设置 `collision_model_complete: true`。带载检查需配置 payload_body 和 profile.attached_box_m，后者为沿 TCP 各轴的包络全尺寸（米）。

运动结果未知时先核对状态并确认停止，不得换 ID 自动重试。
