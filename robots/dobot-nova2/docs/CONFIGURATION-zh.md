# Nova2 配置与测试说明

部署配置保留在本仓库，实现由四个独立共享仓库提供（参见 [依赖清单](../components.lock.yaml)）。标定中的 TCP 高度与桌面几何不是同一个量，原工位沿用示教高度，不自动改成桌面表面高度。

## 本体与 provider

`robonix_manifest.yaml` 中配置机械臂 IP、协议与速度上限，夹爪串口/波特率/地址，相机序列号与模式，以及各服务绑定的 provider。`pick.end_effector_kind` 当前为 `gripper`；换手需要相应 `hand/*` 原语、手型、状态判据及 TCP 配置。

## 工位 workcell.yaml

| 参数                                                 | 作用                                                                                           |
| ---------------------------------------------------- | ---------------------------------------------------------------------------------------------- |
| `frame_id`                                           | 所有命令采用的基座坐标系；当前 `base` 对应 User0                                               |
| `motion_backend`                                     | `native_pose` 使用控制器能力；`model_trajectory` 使用模型规划和轨迹执行                        |
| `allow_native_pose`                                  | 明确允许只做端点检查的控制器运动路径                                                           |
| `calibration_path`                                   | 默认标定文件，相对本部署目录                                                                   |
| `calibrations`                                       | 可选名字→标定文件映射，允许各 profile 选择不同几何来源                                         |
| `ready_pose_path`                                    | 示教准备位文件，必填 `joints_rad`，可选 `joint_names`                                          |
| `named_poses`                                        | `ready`、`observe`、`home` 共用准备位关节角；可将任一项改成独立 `{joints_rad}`，不支持只配位姿 |
| `place_locations_path`                               | 命名地点 JSON                                                                                  |
| `workspace_m`                                        | TCP 位置上下界，单位米                                                                         |
| `maximum_speed_scale`                                | 所有 profile 速度的最大比例                                                                    |
| `motion_timeout_s`                                   | 等待实测运动完成的超时                                                                         |
| `position_tolerance_m` / `orientation_tolerance_deg` | 实测到位容差                                                                                   |

独立命名位格式：

```yaml
named_poses:
  ready: ready
  home: ready
  observe:
    joints_rad: [0.1, -0.2, 0.3, 0.4, 0.5, 0.6]
```

关节角仅展示格式，请使用实测示教值。更多例子见[抓取配置教程](GRASP_CONFIGURATION-zh.md)。

## 抓取 profile

| 参数                                                         | 作用                                                                                                  |
| ------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------- |
| `localization / geometry / approach`                         | 定位来源、抓取几何方法、接近方式                                                                      |
| `observation_pose`                                           | 检测前要到达的位置；空值表示原位观察                                                                  |
| `observation_poses`                                          | 可选有序观察位列表，未找到目标时换下一个观察位                                                        |
| `approach_height_m`                                          | 从抓取点沿反接近方向退开的预抓取距离；当前 0.20 m                                                     |
| `retreat_distance_m`                                         | 默认撤离距离；未填时使用接近距离                                                                      |
| `speed_scale`                                                | 运输/预抓取速度，当前 0.15                                                                            |
| `vertical_speed_scale`                                       | 接近/撤离段速度；对水平段也适用，当前 0.10                                                            |
| `tool_axis_offset_deg`（兼容 `jaw_axis_offset_deg`）         | 工具轴安装角，当前 YAML 为 135°，平行夹爪的无向轴与 −45° 等效，非对称工具不能套用；更换工具需重新确认 |
| `tool_alignment_confirmed`（兼容 `jaw_alignment_confirmed`） | 是否完成实际轴向确认                                                                                  |
| `maximum_calibration_error_m`                                | 接受的标定误差上限                                                                                    |
| `observation_validity_s`                                     | 候选有效期；接近前再次检查                                                                            |
| `tool_timeout_s`（兼容 `gripper_timeout_s`）                 | 末端每次动作等待反馈超时；灵巧手也使用此项                                                            |
| `end_effector`                                               | 工具种类、手型、可选相对设置、预期开度形式及夹持判据                                                  |
| `verification.mode`                                          | `feedback` 或 `feedback_and_vision`                                                                   |
| `recovery`                                                   | 最大尝试数与可重试错误；默认只尝试一次                                                                |
| `minimum_motion_check`                                       | 当前为 `endpoint_only`；完整模型工位可要求 `sampled_collision`                                        |
| `release_retreat`                                            | 释放后是否撤离                                                                                        |
| `approach_offsets_m / retreat_offsets_m`                     | 相对抓取位的基座系有序路点，支持先水平退出再抬升                                                      |
| `tcp_offset_in_grasp_m`                                      | 抓取几何到受控 TCP 的局部偏移，随姿态旋转                                                             |

完整水平、深度、灵巧手示例见 [配置模板](../config/manipulation/grasp_profiles.example.yaml)。

## 地点

当前命名地点保留旧格式：

```json
{"白盒子":{"xy_mm":[-200,100],"release_height_mm":150}}
```

数字仅为格式示例；实际值见 `config/grasp/place_locations.json`。释放 TCP 的 Z 为示教 `z_mm + release_height_mm`，不是自动估计的桌面高度。

还支持精确 SI 位姿：

```json
{"bin":{"pose":{"frame_id":"base","position_m":[-0.2,0.1,0.28],"quaternion_xyzw":[1,0,0,0]}}}
```

给 `place` 指定未配置的目标描述时，只有 profile 配置 `placement.release_offset_m` 才会定位目标并计算释放位。用于视觉地点的高度规则必须现场明确。

`config/manipulation/workcell.yaml` 的 `destination_aliases` 配置名称别名：

```yaml
destination_aliases:
  白色盒子: 白盒子
  白色箱子: 白盒子
```

右侧必须是 `place_locations.json` 中已有的名称。`pick.destinations` 只读返回名称、别名和释放规则，供 Pilot 在抓取前规划，无需读取部署文件。别名不会修改实际坐标或释放高度。

## 抓取与放置连续执行

`pick/place/home` 都已接入 Executor 异步协议：主调用响应顶层有 run_id，配套动作级 status/cancel，旧 operation_id 诊断查询仍可用。当前 Nova2 一次普通 pick 会在同一任务内完成抓取、放到白盒子、归位；Executor 等到整个流程结束后才报告成功。失败、取消或结果未知均跳过后续动作。不要并行下发运动，也不要把受理成功当作完成。

核心目前每 2 秒自动查询；同一任务中的自动后续步骤由技能直接衔接，仍保留实时持物/路径检查，不需要等 Executor 下一次轮询才开始放置。更新后重启本体并新开 Chat 会话，避免旧会话沿用旧行为说明。

## 自动放置与自动回位

配置位置：`config/manipulation/grasp_profiles.yaml → profiles → tabletop → execution`。Nova2 已设置：

```yaml
auto_place: true
default_place_destination: 白盒子
```

默认地点引用 `config/grasp/place_locations.json` 中原有的白盒子坐标 `[-390.62, 286.75] mm`，释放高度仍是示教抓取 Z 上方 150 mm。回位位置来自 `config/manipulation/workcell.yaml` 的 `named_poses.home`，当前指向示教准备位。坐标不写入通用技能代码。

开启时一次 pick 自动放置并空手回位。关闭时抓取、抬升、保持夹持，不再移动。要放到指定地点，请在抓取前关闭自动放置，抓取成功后独立调用 place。独立 place 不自动回位。

`pick.destinations` 返回的 `invocation_policy` 是计划步骤，不代表实际动作已完成。看终态和 `completed_steps` 确认进度。若已释放但回位失败，不要重抓或重复放置。

`release_evidence` 在实测释放成功后立即保存；即使后续可选撤离失败、place 尚未整体成功，也能确认已经释放，不能只根据整体失败重放抓放动作。

## 视觉和验收

默认使用本地 YOLO OBB。参阅[模型与依赖配置](VISION_BACKENDS-zh.md)及[只读检查与抓取验收](ACCEPTANCE-zh.md)。

## 拖动标定后恢复抓取

退出拖动，确保控制器为 TCP/IP 二次开发模式；服务不会自动切换控制模式。 原语在 Dashboard 查询被拒绝时仍可显示有效的 User0/Tool0 实测位姿， 但会将模式和具体错误报告为未就绪，不再以缺少 pose_mm_deg 的 KeyError 结束。

若指令收到 ACK 后没有观察到执行，状态返回 MOTION_NOT_STARTED，并保留 起始/最后实测位姿、目标及运行反馈；这不等同于已到位。不要自动改用 MovJ 或重复 同一动作。检查控制模式、控制权和实际状态后重新连接，再由人工发起新的请求。

## 闲置后的 Dashboard 连接失效

机械臂已使能、空闲且无报警，并不代表旧的 29999 TCP 连接仍然可用。30004 反馈流可能正常，而 Dashboard 查询失败；技能会将控制连接异常列入 faults，阻止抓取。此时“未满足静止且无故障”不能单独解释为机械臂仍在运动，应读取 get_state.dashboard_errors。

驱动对 GetAngle/GetPose/RobotMode/GetErrorID 四种状态查询，在纯只读交换失败后最多重连重查一次；get_state.dashboard_read_recoveries 记录成功恢复次数。使能、停止、清报警、设置与运动均不重放，控制命令回执丢失的锁定也不能由读查询解除。健康连接会复用；只有在发送前已经观察到对端 EOF/reset 时，才在该条新指令首次发送前更换连接。此前“每条动作强制更换连接”的处理已撤销。

`get_state.control_connections` 提供 dashboard/motion 两个通道的端口、broken 状态、连接次数、发送前发现断线的次数，以及 last_failure 的完整命令、CONNECT/SEND/RECEIVE/VERIFY_REPLY 阶段和原因。连接错误正文也带端口与命令名。只要运动通道仍锁定失效，标准状态就会报告未就绪；即使 RobotMode=5、已使能且无报警，也不能开始新抓取。

Pick 不按 `request_id` 去重。通信中断时不要自动重发，即使编号相同也可能再次执行。

## Windows 相机与 WSL 的时钟偏差

`robonix_manifest.yaml` 的 `object_detect_for_arm.config.clock_skew_tolerance_s` 当前为 0.5 秒（允许范围 0～1 秒）；同一时钟来源可设为 0。它用于处理 Windows SDK 工作进程 与 WSL 消费者的小幅时钟偏差，不修改原始采集时间戳，也不修改系统时钟。 `max_frame_age_s` 仍为 3 秒，单调时钟帧龄检测保持启用；缺失时间戳、真正旧帧及超限 未来时间戳仍被拒绝。观察位到达后，按采集时间减去偏差上限判断是否为新帧。 RGB-D 对齐及腕部外参的 30 ms 同步约束保持原标准。

## pick 按需自动使能

配置位置为 `config/manipulation/grasp_profiles.yaml → profiles → tabletop → execution`：

```yaml
auto_enable_arm: true
arm_enable_timeout_s: 10.0
```

Nova2 已设为 true，共享包默认 false。每次仍读取实时状态；已使能且就绪时，不调用准备 RPC 或使能原语。只有未使能、静止且无故障时才使能一次，确认就绪后再观察/抓取。该逻辑不清报警、不上电、不切 TCP 模式、不退出拖动、不在运动中重新使能、不自动重试。

泛用链路是 `pick → arm_manipulation.ensure_ready → arm/enable → 设备 SDK`。其他机械臂可实现同一可选原语；已使能或关闭此选项时不依赖它。超时为就绪确认预算，底层 RPC 另有传输超时；取消/失败不自动失能。

## 抓取 profile 的默认选择

部署默认名称在 `config/manipulation/grasp_profiles.yaml → profiles → tabletop → execution.default_profile_id`，当前为 `tabletop`；对应参数在 `config/manipulation/grasp_profiles.yaml → profiles.tabletop`。普通抓取无需给 Pilot 指定名称：`pick` 的 `profile_id` 可省略或传空字符串；`place` 省略时沿用当前持物的抓取 profile，再回退到部署默认。

`pick.destinations` 只读返回 `default_profile_id`、`available_profile_ids` 及既有地点/自动动作配置；不需要执行 shell 或读取部署文件来猜名称。兼容旧调用传入 `"default"`：仅当没有同名真实 profile 时，它才表示部署默认配置。其他错误名称仍拒绝执行，并列出可用 ID。

部署通过 `path` 绑定四个共享包；修改源码后重新构建并重启相关组件。

## Windows SDK / WSL 相机时间戳漂移

相机原语通过双向单调时钟校验，将 Windows SDK 的采集时刻转换到 WSL 时钟域。标准接口使用 `images.rgb.header.stamp` 表示采集时间，`timestamp_uncertainty_s` 表示时钟与同步的不确定度。相机和检测服务的 `max_frame_age_s` 在本体清单中都设为 10 秒。检测仍检查 `not_before`，不能把到达观察位之前的图像当成新观测。若时间异常，先核对系统时钟和相机积压，不要直接放宽阈值。
