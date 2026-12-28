# Robonix 通用抓取框架：机械臂、相机与末端执行器接入指南

**我想把一台新机械臂接到 Robonix，第一步该做什么？** 先看厂商提供的接口：能不能让末端走直线？能不能读到真实关节角？再看相机能提供什么图，夹爪能不能告诉你它夹到了东西。这三件事决定了要实现哪些原语。

原语可以理解为设备的翻译器。比如抓取框架发出“把夹爪打开”，不同厂商的原语各自把这句话翻译为设备能执行的指令。如果已有原语符合下面的接口约定，就不必改抓取技能。

设备已接好，要设置准备位、抓取方向或自动放置？看[抓取配置教程](GRASP_CONFIGURATION-zh.md)。要编写原语，查参数类型和返回值？看[原语字段手册](PRIMITIVE_CONTRACTS-zh.md)。

| 配置位置                         | 配置内容                                                              |
| -------------------------------- | --------------------------------------------------------------------- |
| 部署清单 `robonix_manifest.yaml` | 在各组件的 `config` 中指定原语和服务的实例 ID、通信协议及配置文件路径 |
| 工位配置 `workcell.yaml`         | 运动后端、坐标系、工作空间、标定文件、准备位和放置地点                |
| 抓取配置 `grasp_profiles.yaml`   | 抓取方向、接近与撤离距离、末端动作和持物判据                          |

下文接口名均省略 `robonix/primitive/` 前缀。例如，`arm/info` 的完整接口名是 `robonix/primitive/arm/info`。配置项 `*_provider_id` 填部署清单中的实例名，而不是接口名。

设备能力由原语统一提供。`arm/info`、`gripper/info` 和 `hand/info` 可以读取驱动的固定配置，无需每次查询硬件。机械臂的 `instance_id` 随驱动启动重新生成，`configuration_revision` 应随控制配置更新。实时状态、故障和采集时间必须来自实际反馈。

## 1. 机械臂接入

接入机械臂时，先决定一件事：**从 A 点移到 B 点，谁来规划各关节的运动？** 厂商控制器负责规划时选 `native_pose`，Robonix 运动服务负责规划时选 `model_trajectory`。

在工位配置中，`motion_backend` 只能填写一个值。以下是选择原生运动后端的配置片段：

```yaml
motion_backend: native_pose
allow_native_pose: true
```

标准 `arm/*` 接口使用 gRPC。新设备只需按选定后端的清单接入。

### 1.1 原生运动后端（`native_pose`）

以垂直抓取苹果为例，框架根据视觉检测结果和标定计算抓取位姿，依次指定以下动作：

- 移动到抓取点正上方 20 cm（由抓取配置中的 `approach_height_m` 决定）。
- 垂直下降到抓取位置。
- 夹紧后垂直抬升。

框架指定每段的目标和运动方式，机械臂原语通过厂商接口下发指令，控制器负责协调各关节。以其中一段位姿运动为例：

```text
Pick 抓取技能
      ↓
arm_manipulation 运动服务
      ↓
arm/move_pose 原语
      ↓
厂商控制接口（点到点运动或笛卡尔直线运动）
      ↓
机械臂控制器计算并执行运动
```

如果控制器具备下表能力，且任务只要求端点可达性检查，可优先选用此后端。框架检查目标位姿是否在工作空间内、是否有逆解，**不做碰撞检查**。

**新设备接入要求：10 个机械臂接口。** 运动指令及其状态查询和取消接口分别计数。

| 接口                                                                  | 用途                                                                  |
| --------------------------------------------------------------------- | --------------------------------------------------------------------- |
| `arm/info`、`arm/get_state`、`arm/stop`                               | 声明能力、读取实测关节和末端位姿、停止运动                            |
| `arm/solve_ik`                                                        | 检查目标位姿是否有逆解                                                |
| `arm/move_pose`、`arm/move_pose/status`、`arm/move_pose/cancel`       | 执行、查询和取消位姿运动，支持 `CONTROLLER_PTP` 和 `CARTESIAN_LINEAR` |
| `arm/move_joints`、`arm/move_joints/status`、`arm/move_joints/cancel` | 执行、查询和取消关节角运动，用于按示教关节角到达观察位或回位          |

### 1.2 模型轨迹后端（`model_trajectory`）

**Robonix 运动服务规划轨迹，机械臂按轨迹执行。** 例如，某台机械臂不能直接接收末端位姿指令，但能按指定时间执行一组关节轨迹点，就可以考虑这一后端。

在工位配置中设置 `motion_backend: model_trajectory`。运动服务从工位的 `robot_model.path` 加载本体提供的 URDF 或 MJCF 文件，不需要模型原语。切换前，须确认机械臂支持带时间的轨迹执行，且模型已包含工具和工位的碰撞几何。

运动服务根据机器人模型（URDF 或 MJCF）完成以下工作：

1. 根据目标位姿求解关节角，或直接使用示教的目标关节角。
2. 从实测关节位置出发，规划到目标的路径。
3. 沿路径采样，检查是否发生碰撞。
4. 根据速度和加速度限制为轨迹点分配时间，再下发轨迹。

```text
Pick 抓取技能
      ↓
arm_manipulation 运动服务
      ├── 加载本体模型文件（workcell.robot_model）
      ├── 正逆运动学计算
      ├── 路径规划
      ├── 采样碰撞检查
      └── 生成关节轨迹
      ↓
arm/execute_trajectory 原语
      ↓
机械臂执行轨迹
```

**新设备接入要求：6 个机械臂接口和 1 个模型接口。** 连续调用单点 `arm/move_joints` 不能保证各轨迹点的到达时间，不能替代轨迹执行接口。

| 接口                                                                                       | 用途                                                           |
| ------------------------------------------------------------------------------------------ | -------------------------------------------------------------- |
| `arm/info`、`arm/get_state`、`arm/stop`                                                    | 声明能力、读取实测关节、停止运动。没有末端反馈时由模型计算位姿 |
| `arm/execute_trajectory`、`arm/execute_trajectory/status`、`arm/execute_trajectory/cancel` | 执行、查询和取消关节轨迹                                       |

带载规划还需要模型中的 `payload_body` 和抓取配置中的 `attached_box_m`（物体包围盒的三个边长，单位为米）。采样检查不能保证采样点之间绝对无碰撞。

### 1.3 两种后端对比

| 对比项                       | `native_pose`          | `model_trajectory`           |
| ---------------------------- | ---------------------- | ---------------------------- |
| 谁负责逆运动学与路径规划     | 厂商控制器             | Robonix 运动服务             |
| 机械臂是否必须支持笛卡尔指令 | 是                     | 否                           |
| 框架侧检查                   | 端点可达性，不检查碰撞 | 沿规划路径采样检查碰撞       |
| 关节角回位如何执行           | 直接下发目标关节角     | 规划到目标关节角的轨迹并下发 |

下表按动作合并展示。每个必需的运动动作都要提供同名的 `/status` 和 `/cancel`，具体名称见上方分项清单。

| 原语接口                   | 原生运动后端 | 模型轨迹后端 |
| -------------------------- | ------------ | ------------ |
| `arm/info`                 | 必需         | 必需         |
| `arm/get_state`            | 必需         | 必需         |
| `arm/stop`                 | 必需         | 必需         |
| `arm/enable`               | 按需         | 按需         |
| `arm/solve_ik`             | 必需         | 不需要       |
| `arm/move_pose`            | 必需         | 不需要       |
| `arm/move_joints`          | 必需         | 不需要       |
| `arm/execute_trajectory`   | 不需要       | 必需         |
| 本地 URDF 或 MJCF 模型文件 | 不需要       | 必需         |

**两种后端的共同要求：**

- 设备需要使能且希望 Pick 自动使能时，提供 `arm/enable` 并在 `grasp_profiles.yaml` 对应方案的 `execution` 中设置 `auto_enable_arm: true`。已使能时不会重复调用。无使能概念的设备将 `arm/info` 的 `enable_policy` 和实测状态的 `drive_state` 都设为 `NOT_APPLICABLE`。

### 1.4 先读一次机械臂状态

把 `arm_manipulation` 服务的 `arm_provider_id` 指向机械臂实例。先调用 `arm/info`，再调用 `arm/get_state`，不需要移动机械臂。

假设第一条返回关节名 `["shoulder","elbow"]`，第二条返回 `joint_names: ["elbow","shoulder"]` 和 `positions_rad: [0.4,0.1]`。肩关节的实测角度是 **0.1 rad**，不是 0.4。按名字匹配，不能只看数组位置。原生后端还要读到有效的末端位姿。`arm/state`、`arm/joint_states` 和 `arm/end_pose_stamped` 是可选的持续订阅接口，不必为了 Pick 全部实现。

## 2. 相机接入

在检测服务 `object_detect_for_arm` 中，`camera_provider_id` 指定相机实例，`camera_protocol` 指定采集方式。采集方式与检测后端（如 YOLO、VLM）可以独立选择。

| `camera_protocol` | 必需接口          | 传输  | 适用场景                                                 |
| ----------------- | ----------------- | ----- | -------------------------------------------------------- |
| `standard`        | `camera/capture`  | MCP   | 平面抓取只取彩色图；相机能提供配准深度时也可用于三维抓取 |
| `snapshot_grpc`   | `camera/snapshot` | gRPC  | 按需获取单帧校正彩色图像                                 |
| `snapshot`        | `camera/snapshot` | MCP   | 按需获取单帧校正彩色图像                                 |
| `ros2`            | `camera/rgb`      | ROS 2 | 从连续图像流读取带采集时间的校正彩色图像                 |

**平面抓取**只需要彩色图像和对应的平面标定。使用 `standard` 时，检测服务请求 `require_depth: false`。使用其余三种协议时，还需在检测服务中配置光学坐标系 `optical_frame_id` 和标定对应的相机版本 `camera_revision`。更换相机后，即使分辨率相同，也要重新核对标定。

**三维抓取**使用 `standard`。相机必须提供同一次采集、像素已对齐的彩色图和深度图，以及内参和时间信息。固定相机需标定相机到基座的变换；腕部相机需标定相机到工具的变换，并提供曝光时刻工具相对基座的位姿。

## 3. 末端执行器接入

在 `pick` 的配置中，将 `end_effector_provider_id` 设为末端原语实例名，`end_effector_kind` 设为 `gripper` 或 `hand`。抓取配置中的 `end_effector.kind` 必须与之相同。

| 末端类型           | 必需接口（MCP）                                | 反馈方式（选一种）                                                                                                |
| ------------------ | ---------------------------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| 平行夹爪 `gripper` | `gripper/info`、`gripper/open`、`gripper/grip` | `gripper_feedback_transport: grpc` 对应 `gripper/get_state`；`ros2` 对应 `gripper/state`                          |
| 灵巧手 `hand`      | `hand/info`、`hand/move_joint`                 | `hand_feedback_transport: mcp`（默认）对应 `hand/get_state`；`ros2` 对应 `hand/state_joint`，仅适用于关节位置判据 |

**夹爪**需要实测反馈来区分空抓、持物和滑落，不能仅根据闭合命令成功判断已抓住物体。设备或抓取配置要求预期物体宽度时，抓取规划还须提供有效的宽度估计。

**灵巧手**按设备声明的轴名和归一化值配置预张开、闭合和释放手型。使用接触力判据时必须有实测力反馈；只有位置反馈时，可用经过标定的关节受阻区间 `joint_bands` 区分持物和空抓。配置关节速度或力矩上限时，才需要相应的 `hand/set_joint_speed_limits` 或 `hand/set_joint_torque_limits`。

更换工具后，重新核对工具中心点（TCP）、工具轴偏角 `tool_axis_offset_deg` 和动作超时 `tool_timeout_s`。实际核对轴向后再将 `tool_alignment_confirmed` 设为 `true`。

## 4. 把设备接到服务上

假设部署清单中三个原语实例分别叫 `left_arm`、`overhead`、`tool`。下面是各组件的 `config` 片段，省略了包路径和其他参数：

```yaml
service:
  - name: arm_manipulation
    config:
      arm_provider_id: left_arm
  - name: object_detect_for_arm
    config:
      camera_provider_id: overhead
      camera_protocol: standard
  - name: grasp_planning
    config:
      default_profile_id: tabletop
skill:
  - name: pick
    config:
      arm_manipulation_provider_id: arm_manipulation
      object_detect_for_arm_provider_id: object_detect_for_arm
      grasp_planning_provider_id: grasp_planning
      end_effector_provider_id: tool
      end_effector_kind: gripper
      gripper_feedback_transport: grpc
```

换相机时，先改检测服务中的相机实例和采集协议，再更新标定。换机械臂时，先改运动服务中的机械臂实例，再重新示教各位置。夹爪换成灵巧手时，要同时换末端类型、反馈方式、抓取手型和持物判据。

## 5. 接入验收

1. **核对配置。** 在 `pick` 中用 `object_detect_for_arm_provider_id`、`grasp_planning_provider_id`、`arm_manipulation_provider_id` 分别绑定检测、抓取规划和运动服务。三个服务和 `pick` 的 `workcell_path` 应指向同一份工位配置；抓取规划服务和 `pick` 还应共用 `profiles_path` 和 `default_profile_id`。
2. **验证只读反馈。** 不下发运动指令，读取机械臂和末端状态、采集图像。核对关节名、坐标系、时间戳、图像尺寸和标定版本。跨主机部署先校时，不能用接收时间替代采集时间。
3. **验证规划。** 选取位置已知的目标，核对检测中心、抓取方向、接近与撤离路径。确认运动后端的检查等级满足抓取配置的 `minimum_motion_check`。仿真和离线检查不能替代实机验收。
4. **分步验证实机。** 确认急停可用、工作区无人、末端空载后，在现场监护下低速验证观察位、目标上方待抓位和回位。确认工具方向及间隙，再测试抓取、持物、释放与回位。反馈过期、运动结果不明或无法确认持物时，先停止测试并检查现场，不自动重试。

反馈时效分别由运动服务的 `arm_state_max_age_s`、`pick` 的 `tool_feedback_max_age_s` 和检测服务的 `max_frame_age_s` 控制。前两项默认均为 2 秒，允许范围为 (0, 10\] 秒。

更换标定前，确认没有正在执行的任务且末端空载。更新标定后，重启相关服务和技能，使其加载同一版本的工位数据。
