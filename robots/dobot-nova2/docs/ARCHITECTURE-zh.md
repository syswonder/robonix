# 通用抓取实现与契约说明 · v0.3

本体通过配置绑定单臂抓取和放置服务。详细接口与测试步骤见[验收说明](ACCEPTANCE-zh.md)。

## 1. 分层与包边界

```mermaid
flowchart TD
  Pilot[Pilot 一次规划组合流程] --> Executor[Executor 顺序执行并自动等待]
  Executor --> Pick[skill.pick]
  Pick --> Detect[service.object_detect_for_arm]
  Pick --> Grasp[service.grasp_planning]
  Pick --> Motion[service.arm_manipulation]
  Pick --> Tool[gripper / hand 原语]
  Detect --> Camera[camera 原语]
  Motion -.模型后端读取.-> Model[本体 URDF 或 MJCF 文件]
  Motion --> Arm[arm 原语]
  Config[部署配置 / URDF / 标定 / 工位] -.-> Detect
  Config -.-> Grasp
  Config -.-> Motion
  Config -.-> Pick
```

部署绑定四个独立软件包。机械臂和相机的单位、时间与厂商命令转换在原语中完成。技能执行声明式阶段，规划服务计算抓放几何，运动服务负责路径验证与到位确认。

独立仿真本体的 MuJoCo 原语可提供实际动力学、相机与传感反馈；它们不随这四个共享包分发。算法服务中的 `robot_model.py` 将 MuJoCo 用作通用模型/碰撞计算库，不访问模拟器的控制对象。

## 2. 任务入口

| 接口     | 输入                                                        | 完成语义                                                        |
| -------- | ----------------------------------------------------------- | --------------------------------------------------------------- |
| `pick`   | `object_description, request_id, profile_id`                | 获取新观测、选择候选、闭合与撤离；按部署策略可继续放置/回位     |
| `place`  | `destination` 或 `pose_json`，以及 `request_id, profile_id` | 持物验证、释放确认、可选撤离                                    |
| `home`   | `request_id, pose_name`                                     | 到独立配置的命名位；不附带开合动作                              |
| `status` | `run_id` 或 `operation_id`                                  | 查询当前任务；省略编号时返回运行中的任务或 `IDLE`               |
| `cancel` | `operation_id`                                              | 请求取消；实际运动停止确认后才结束，不能把停止 ACK 当作实际停止 |

前三者每次受理都生成新的 `operation_id`，不根据 `request_id` 去重。已有任务执行时拒绝并发提交。Pick 仅在内存中保留一个任务，供 Executor 按编号获取结果。下一次提交或重启后旧编号失效，重启不恢复也不重放动作。

异步控制面按 Executor 约定声明 `{pick,place,home}/status` 和 `/cancel`，响应顶层带 `run_id/state/detail`。run_id 等于 operation_id；旧 result_json、operation_id 查询保留。外层 QUEUED→PENDING、CANCELING→RUNNING、OUTCOME_UNKNOWN→FAILED；原始状态及错误完整保留在 result_json。初始请求拒绝使用 MCP 错误，不允许 Executor 把旧任务误当作新任务。

`grasp_profiles.yaml` 中所选方案的 `execution.auto_place` 为 true 时，pick 依次抓取、抬升、放到默认地点、确认释放、空手回位。为 false 时，pick 抬升后保持夹持，等待新指令。独立 place 不回位。失败、取消或结果未知时不继续执行，`completed_steps` 保留已完成的步骤。

诊断接口 status/cancel 接受 run_id 或旧 operation_id，子契约共用同一个 MCP 工具，不重复注册同名函数。

`destinations()` 在启动前只读查询地点、别名、释放规则及 automatic_actions 策略。Nova2 的 `pick.config.destination_aliases` 将“白色盒子”“白色箱子”映射至“白盒子”；实际坐标/释放高度仍在 `config/grasp/place_locations.json`。Pilot 无需持物后再逐层翻找配置。

`place` 优先解析配置地点；显式 SI 位姿适合已知坐标和堆叠槽位。未配置的目标描述只有在 profile 配置 `placement.release_offset_m` 时才启动视觉定位，避免猜测释放高度。

堆叠、分拣、抓后返回、连续搬运通过基本操作组合保留。Pilot 可以规划确定的调用序列。组合过程中任一步失败即结束，不继续释放。它们不作为另一套硬件绑定抓取技能。

## 3. 配置维度

| 维度            | 已实现值                                                     | 含义                                                       |
| --------------- | ------------------------------------------------------------ | ---------------------------------------------------------- |
| `localization`  | `planar / rgbd`                                              | 固定平面标定，或配准深度与相机外参                         |
| `geometry`      | `rectangle / fixed_pose / envelop / surface / support_plane` | 平面特征；示教手型包络；可见平面拟合；物体外围承托面拟合   |
| `approach.mode` | `vertical / direction / surface_normal`                      | 垂直、指定基座方向、所拟合法向                             |
| 末端            | `gripper / hand`                                             | 自适应夹持，或命名关节手型及分阶段闭合                     |
| 验证            | `feedback / feedback_and_vision`                             | 必须的设备反馈；可叠加视觉复核                             |
| 恢复            | 有限 `max_attempts` 与错误白名单                             | 未找到目标、没有可行候选、过期观测、确认空抓等情况重新观察 |

旧的 `strategy: planar_top/depth_geometry/side_approach/hand_envelop` 作为兼容配置保留。未填写的新字段会归一化成明确的策略维度。所有策略均受工作区、速度上限、标定误差、反馈新鲜度及工具安装确认约束。

`envelop` 是**基于配置手型和目标几何的包络流程**，不是任意物体的自动手指接触优化器。`surface/support_plane` 是几何抓取，不是全场景学习型任意 6D 抓取网络。

## 4. 检测、观测与坐标

`object_detect_for_arm.detect_object` 接收目标描述、观测最早时间、是否需要三维以及标定选择。VLM/YOLO（OBB 或普通框）/HSV 共用检测输出。`selection` 可选择唯一目标、最左、最右、最大或最高置信度；配合取物 ROI，可以连续处理同类物体。三维模式同时输出 `position_base_m`、`position_frame_id`，抓取之外的调用者也能复用。

观测包含图像帧 ID、相机指纹、采集时间、标定 ID、尺寸和匹配的深度。深度为配准到去畸变颜色图的 optical-Z，单位米；RGB 与深度的时间差不得超过 30 ms。拒绝无效深度，不以桌面值填洞。

相机消费者允许配置 `clock_skew_tolerance_s`（默认 0.5 s，范围 0～1 s），用于不同操作系统进程的有界时钟偏差。原始采集时间戳保留；到位后新帧与候选有效期使用 `capture_stamp - capture_time_uncertainty_s` 的保守下界。单调帧龄与过期时间戳仍检查，RGB-D/TF 的 30 ms 同步要求不受此项放宽。

固定相机使用 `T_base_camera`。腕部相机使用 `T_base_tool(exposure) × T_tool_camera`；快照必须携带同曝光时刻的工具变换和时间戳。本体默认使用固定相机；腕部相机须额外提供同步的变换，不能用运动后读取的 TCP 代替。

一个 workcell 可以配置多份 `calibrations`，profile 用 `calibration` 选择。默认的 `calibration_path` 兼容旧部署。不同 profile 可以选择平面或 RGB-D 标定，无需另写技能。

多观察位通过 `observation_poses` 指定；逐位移动、等实际到位、取新帧。未发现目标时才尝试下一个位置。像素单应矩阵只适用于其标定视角；移动腕部相机推荐使用 RGB-D 和时刻外参。

## 5. 抓取规划与候选

`grasp_planning.grasp_request` 输出有序候选，含 TCP 抓取、预抓取、撤离位姿、接近方向、评分、末端动作和观测版本。技能逐个验证完整进退路径，拒绝不可达/碰撞候选后尝试下一个；格式错误、设备错误不被当成普通候选失败吞掉。

- `fixed_pose`：普通框只定位中心，必须显式配置工具四元数；不推断短轴。支持平面或 RGB-D 定位，未知开度不会伪装成已测宽度。
- `rectangle/envelop`：将图像特征映射到示教平面，固定 Z；闭合方向来自特征或配置。
- `surface`：在目标可见面内拟合平面，以其法向产生抓取姿态。要求可见平面证据。
- `support_plane`：在目标外围拟合承托面，测量目标中心深度和相对承托面的高度；目标可为曲面，接近方向来自承托面法向。
- 深度候选考虑夹爪对称方向、近方形目标的两个闭合轴；`orientation_candidates_deg` 可配置额外方向。
- `tcp_offset_in_grasp_m` 表达抓取几何到被控制 TCP 的偏移，随抓取姿态旋转，不是固定世界偏移。

`approach_offsets_m`、`retreat_offsets_m` 是相对抓取 TCP 的基座系有序路点；空值时沿默认接近方向进退。水平抓取可先横向退出，再抬升。每一段明确声明直线或自由运动。

候选与输入通过 `observation_id/calibration_id/valid_until` 绑定，过期或配置不一致时不继续接近。

## 6. 执行器与末端

默认流程：

`PRESHAPE → PREGRASP → APPROACH → CLOSE → VERIFY → RETREAT → VERIFY`

配置可以决定验证阶段出现的位置，PRESHAPE 可以放在 PREGRASP 前或后，但必须在 APPROACH 前；必须保留预抓取、接近、闭合、撤离的顺序及最后验证。执行器只解释已实现的标准步骤，不执行配置里的任意代码。

两指夹爪使用官方 `gripper/info/open/grip`，依据新鲜的测量反馈确认持物。标准 `gripper/state` 保持 ROS 状态流；无 ROS 的 Nova2 使用 gRPC `gripper/get_state`，不能重定义同名接口。不会仅根据开口或命令成功推断接触。闭合完成要求停稳；运输中允许自适应夹爪随动，但仍须有新鲜的持物反馈。有效的米制开度范围存在时，预开还需测量宽度确认；范围未知时只确认停稳与未持物，不能据此声称达到绝对开度。TG-9801 不声明未验证的米制 move/stop 能力，非零相对速度/力设置也不被静默忽略。

灵巧手使用标准 `hand/info`、`hand/move_joint` 和 `hand/get_state`（MCP）。ROS 2 的 `hand/state_joint` 只提供关节位置，不能用于接触力判据。

可选的 `joint_speed_limits/joint_torque_limits` 通过标准 hand 接口设置设备相对限值，需要原语实际提供该能力。`close_sequence` 可依次执行预弯曲、包络等手型；中间阶段确认目标关节位置，最终阶段确认夹持。`holding.mode` 支持实测多指接触，或命名关节受阻区间。手型到位本身不代表持物。

抓取、回位要求实测空载，放置要求实测持物。负载判定不依赖旧任务。视觉验证失败、取消或放置规划失败不会自动松开。掉物或反馈不新鲜会停止后续搬运。设备执行结果未知、未确认停止、设备故障不自动重试。

有限重试先确认末端静止且未持物，再沿已验证撤离路径退出，重新观察。检测阶段失败不移动末端退出，不重复关闭旧候选。

## 7. 运动与模型

`arm_manipulation` 提供 `inspect/ensure_ready/plan_motion/move_to_pose/move_to_joints/move_to_named/status/stop/cancel`。

`model_trajectory` 从 `workcell.yaml` 的 `robot_model.path` 加载完整的 URDF 或 MJCF 模型，执行逆解、关节限位及采样碰撞检查。持物时根据 `attached_box_m` 在工具处增加负载包围盒。静态模型不追踪工位中移动的障碍物。

轨迹使用 `joint_names/points` 的 JointTrajectory 结构，停点间使用五次插值，约束速度与加速度；`execute_trajectory` 校验时间、名字、起点和限位，并返回异步运行 ID。实测静止且达到目标后才报告成功。

当前 `native_pose` 后端保留给有控制器 IK/笛卡尔运动能力的设备。其检查等级为 `endpoint_only`，不能满足要求 `sampled_collision` 的 profile。Nova2 当前仍用这一后端；它的裸臂 URDF 尚没有完整夹爪/工位碰撞模型，描述原语明确标记为不完整，不能直接启用完整模型后端。

采样碰撞检查不是连续碰撞的数学证明；动态工位在执行前重新建模/检查。当前没有 MoveIt 级全局动态规划，也没有双臂协调、任意物体自动附着形状推理。

## 8. 放置和回位

命名地点保存独立释放位姿，或旧配置的 XY＋相对示教 Z 的高度。释放姿态、侧向接近、撤离与运输高度可以配置。视觉地点定位在 `grasp_planning.plan_place` 中处理，高度由 profile 明确给出。

`named_poses` 中各项指向 `ready` 或包含示教 `joints_rad` 与可选 `joint_names` 的映射。所有命名终点都使用关节角。回位要求空载，低于净空高度时先直线抬升。原生后端实测抬升到位后执行关节回位；模型后端规划到关节终点的轨迹。
