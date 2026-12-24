# robonix.service.arm_manipulation

规划、校验并执行命名位、关节和笛卡尔运动。原生后端只声称端点检查；模型后端按采样路径检查并发送时间化关节轨迹。

## 依赖与配置

通过 `arm_provider_id` 绑定 [arm](https://github.com/syswonder/robot-dobot-nova2/tree/main/primitives/nova2_arm) 的 info、get_state、stop，按需使用 enable。仅调用标准机械臂 gRPC 接口。原生后端必须提供 move_pose、move_joints、solve_ik，两个运动动作均需 status 和 cancel。模型模式使用 execute_trajectory 及其 status、cancel。`workcell.yaml` 的 `robot_model` 指定 `format: urdf` 和 `tip_link` 或 `format: mjcf` 和 `tool_site`，`path` 相对于部署根目录。核对关节顺序、工具与工位碰撞几何后才可设置 `collision_model_complete: true`。带载检查需配置 payload_body 和 profile.attached_box_m，后者为沿 TCP 各轴的包络全尺寸（米）。

运动动作按族提供同一 ID 的 status 和 cancel。arm_state_max_age_s 默认 2 秒。inspect.pose_source 为 device、model_fk 或 unavailable；设备不提供末端反馈时，只有完整的 model_trajectory 后端能用实测关节进行正解。所有命名位使用 joints_rad 作为终点，可选 joint_names，不配置笛卡尔终点。必要的抬升由实测位姿或模型正解计算。标准 arm/state、joint_states 和 end_pose_stamped 流不作为抓取前提。

组件版本 `0.3.0`。在机器人部署的 `service` 中配置实例名、来源和 [config](config.example.yaml)。字段说明见 [config.spec](config.spec)。相对路径从本体根目录解析；独立运行时设置 `ROBONIX_PICK_CONFIG_ROOT`。不把标定、工位、设备地址或密钥放入共享包。

```yaml
- name: arm_manipulation
  url: https://github.com/syswonder/service-arm-manipulation-rbnx
  branch: main
  # config: 参见 config.example.yaml
```

## 构建与调用

安装 Robonix CLI、uv 和 Python 3.11，在仓库根目录运行：

```bash
rbnx validate .
bash scripts/build.sh
```

构建只使用本包文件和已安装的 Robonix SDK。由本体的 `rbnx boot` 管理生命周期。接口见 [CAPABILITY.md](CAPABILITY.md)，机器可读定义见 [capabilities](capabilities)。

inspect、ensure_ready 不发位移命令；ensure_ready 只在明确允许且未使能时尝试使能。plan_motion 返回 plan_id 和逐项检查证据。move_to_pose 带 plan_id 与 segment_index 按顺序消耗计划；move_to_named 只执行示教关节目标，必要时先做笛卡尔直线抬升。move_to_joints 接受关节目标。三个运动入口要求 request_id 和 deadline_unix_s。status 只查 operation_id，cancel 针对该任务，stop 针对设备。只有 SUCCEEDED 且 outcome=CONFIRMED 才表示实测完成。
