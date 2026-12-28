# Robonix 抓取原语字段手册

## 原语契约来源对照表

本手册涉及的 47 个标准原语接口中，**Robonix 主仓原有 28 个，本次改造新增 19 个**。以下按接口 ID 对比改造前的 `dev` 基线（`fc9c852`）和契约分支（`ddd5a07`），省略公共前缀 `robonix/primitive/`。表中的“新增”指本次分支引入，不表示已合入主仓。

本次改造保留原有接口及消息格式。新增接口主要解决三个问题：执行前确认设备状态，执行中跟踪和取消指定动作，以及将图像与对应的位姿、标定数据配对。不同设备按实际能力选择接口，无需全部实现。

| 设备与用途             | 主仓原有                                                                                | 本次新增                                                                              | 新增理由与适用场景                                                                                                                                                           |
| ---------------------- | --------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 机械臂：设备能力       | 无                                                                                      | `arm/info`                                                                            | 原有反馈只描述当前读数，无法据此确定关节限位、受控点或支持的运动方式。运动服务读取设备能力后，可在规划前排除不支持的指令。                                                   |
| 机械臂：整机状态查询   | 无                                                                                      | `arm/get_state`                                                                       | 关节角和末端位姿无法反映控制权、使能状态和故障。抓取前可一次读取整机状态，避免将静止但未使能的机械臂判为就绪。                                                               |
| 机械臂：整机状态订阅   | 无                                                                                      | `arm/state`                                                                           | 监控程序需要持续获取整机状态。订阅与 `arm/get_state` 相同的消息结构，可以减少重复查询，也无需自行拼接多路反馈。                                                              |
| 机械臂：关节与末端反馈 | `arm/joint_states`<br>`arm/end_pose`                                                    | `arm/end_pose_stamped`                                                                | `arm/end_pose` 使用的 Pose 不含采集时间和参考系。新增接口使用 PoseStamped，便于将末端位姿与相机曝光时刻对齐。`arm/joint_states` 使用的 JointState 已含时间戳，无需另设接口。 |
| 机械臂：使能与失能     | 无                                                                                      | `arm/enable`                                                                          | 驱动已激活不代表电机已使能。该接口将电机使能、失能与驱动生命周期分开，并通过实测状态确认结果。                                                                               |
| 机械臂：停止运动       | 无                                                                                      | `arm/stop`                                                                            | 取消单个动作不能说明整台机械臂已静止、队列已清空。异常中断时需要分别确认这两项结果，防止排队动作继续执行。                                                                   |
| 机械臂：逆运动学求解   | 无                                                                                      | `arm/solve_ik`                                                                        | 规划服务需要在机械臂移动前筛选候选位姿。该接口仅计算关节解，不下发运动；有解也不代表整条路径无碰撞。                                                                         |
| 机械臂：关节运动       | `arm/joint_command`                                                                     | `arm/move_joints`                                                                     | `arm/joint_command` 可以发送关节目标，但不返回执行编号。新接口可按示教关节角回位并跟踪本次动作，避免对已知关节目标重新求逆解。                                               |
| 机械臂：末端位姿运动   | `arm/pos_command`                                                                       | `arm/move_pose`                                                                       | `arm/pos_command` 只给出目标位姿，无法指定中间路径。新接口可区分点到点运动与直线运动，例如垂直下降时要求工具沿直线接近物体。                                                 |
| 机械臂：轨迹执行       | 无                                                                                      | `arm/execute_trajectory`                                                              | 逐次发送关节目标无法约定各点的到达时间。模型轨迹后端需要一次提交带时间的完整轨迹，让控制器按规划节奏执行。                                                                   |
| 机械臂：运动状态查询   | 无                                                                                      | `arm/move_joints/status`<br>`arm/move_pose/status`<br>`arm/execute_trajectory/status` | 指令被受理不代表已经到位。按编号查询可以区分执行中、成功、失败和结果未明；提交回执丢失时，也可通过原请求编号查证，避免重复运动。                                             |
| 机械臂：取消指定运动   | 无                                                                                      | `arm/move_joints/cancel`<br>`arm/move_pose/cancel`<br>`arm/execute_trajectory/cancel` | 用户取消任务时，应只取消指定编号的动作。即使取消请求延迟到达，也不应中断随后启动的新动作。                                                                                   |
| 相机：按需采集         | `camera/snapshot`<br>`camera/depth_snapshot`                                            | `camera/capture`                                                                      | 分别调用彩色和深度快照，无法保证两张图来自同一次采集。新接口一次返回图像、匹配的内参和采集时间；平面抓取只取彩色图，三维定位可同时请求已对齐的深度图。                       |
| 相机：图像流与标定参数 | `camera/rgb`<br>`camera/depth`<br>`camera/intrinsics`<br>`camera/extrinsics`            | 无                                                                                    | 无                                                                                                                                                                           |
| 夹爪：能力与反馈       | `gripper/info`<br>`gripper/state`                                                       | `gripper/get_state`                                                                   | `gripper/state` 适合连续监测。抓取技能在闭合或释放后可按需读取同一格式的实测状态及故障列表，无需一直订阅，也无需根据指令回执推断夹持结果。                                   |
| 夹爪：开合与停止       | `gripper/open`<br>`gripper/grip`<br>`gripper/move`<br>`gripper/stop`                    | 无                                                                                    | 无                                                                                                                                                                           |
| 灵巧手：能力与反馈     | `hand/info`<br>`hand/state_joint`<br>`hand/state_finger`                                | `hand/get_state`                                                                      | 原关节流只有位置。抓取前后还需按需核对采集时间、运动和故障状态。具备力传感器的手可同时报告各接触点的实测力。                                                                 |
| 灵巧手：按关节控制     | `hand/move_joint`<br>`hand/set_joint_speed_limits`<br>`hand/set_joint_torque_limits`    | 无                                                                                    | 无                                                                                                                                                                           |
| 灵巧手：按手指控制     | `hand/move_finger`<br>`hand/set_finger_speed_limits`<br>`hand/set_finger_torque_limits` | 无                                                                                    | 无                                                                                                                                                                           |
| 驱动生命周期           | `arm/driver`<br>`camera/driver`<br>`hand/driver`                                        | 无                                                                                    | 无                                                                                                                                                                           |

**快速查找：** [机械臂状态](#arm) · [运动指令](#motion) · [相机](#camera) · [夹爪](#gripper) · [灵巧手](#hand) · [驱动生命周期](#model)

<a id="arm"></a>

## 1. 机械臂能力与状态

### 1.1 `arm/info`：设备能力

`arm/info` 使用空请求，返回设备支持的功能及配置。执行运动前，还需通过 `arm/get_state` 确认机械臂当前是否就绪。

本文中的“通用响应”包含 `ok: bool` 和 `message: string`，分别表示请求处理结果和说明信息。下表列出 `arm/info` 在通用响应之外返回的字段。

| 响应字段                 | 类型      | 含义与例子                                                                                                                                                   |
| ------------------------ | --------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `instance_id`            | string    | 本次驱动启动的唯一编号。驱动重启后必须变，例如 `arm-boot-42`。                                                                                               |
| `configuration_revision` | string    | 当前控制配置版本。基座、受控点、关节集合、限位或运动设置变更后应更新。                                                                                       |
| `base_frame_id`          | string    | 描述目标坐标的参考系，例如 `base`。                                                                                                                          |
| `controlled_frame_id`    | string    | 受控点的坐标系名称，例如法兰 `flange` 或工具中心点 `tcp`。两者的位置和朝向可能不同，不能混用。                                                               |
| `joint_names`            | string[]  | 全部受控关节的唯一名称及标准顺序，例如 `["j1","j2"]`。                                                                                                       |
| `lower_limits_rad`       | float64[] | 各关节下限，顺序同上。                                                                                                                                       |
| `upper_limits_rad`       | float64[] | 各关节上限。缺少可靠限位时，上下限同时返回空数组，不可用零代替未知限位。                                                                                     |
| `operations`             | string[]  | 实际支持的动作短名，如 `["stop","enable","solve_ik","move_pose","move_joints"]`。模型后端可声明 `execute_trajectory`。每种运动动作都要有对应查询和取消接口。 |
| `path_types`             | string[]  | `CONTROLLER_PTP` 表示控制器规划点到点运动；`CARTESIAN_LINEAR` 表示受控点走直线。只列真实支持的方式。                                                         |
| `enable_policy`          | string    | `REQUIRED` 表示运动前必须使能；`NOT_APPLICABLE` 表示设备不需要使能。驱动尚未实现使能功能时不得以此代替。                                                     |

### 1.2 `arm/get_state` 和 `arm/state`：整机状态查询与订阅

`arm/get_state` 使用空请求，返回通用响应和 `state: ArmState`，适用于抓取前的状态检查。`arm/state` 直接推送 `ArmState` 消息，适用于实时监控。

| ArmState 字段         | 类型      | 含义                                                                                             |
| --------------------- | --------- | ------------------------------------------------------------------------------------------------ |
| `instance_id`         | string    | 应与 `arm/info` 中的实例编号一致。编号不一致可能表示数据来自重启前的驱动。                       |
| `sampled_at_unix_s`   | float64   | 实际采集的 Unix 时间，带小数秒，不是消息发出的时间。                                             |
| `control_source`      | string    | `EXTERNAL` 允许外部控制；`UNKNOWN` 不能证明控制权在当前程序。                                    |
| `drive_state`         | string    | `ENABLED` 已使能，`DISABLED` 未使能，`NOT_APPLICABLE` 无使能机制，`UNKNOWN` 无法确认。           |
| `motion_state`        | string    | `IDLE` 静止，`EXECUTING` 在执行，`UNKNOWN` 未知。静止不一定已使能。                              |
| `fault_state`         | string    | `CLEAR` 确认无故障，`PRESENT` 有故障，`UNKNOWN` 无法判断。                                       |
| `faults`              | string[]  | 具体故障码或说明。空数组不能代替 `fault_state=CLEAR`。                                           |
| `frame_id`            | string    | 实测位姿所用的参考系，对应基座。                                                                 |
| `controlled_frame_id` | string    | 实测位姿对应的受控点坐标系，须与设备声明一致。                                                   |
| `pose_valid`          | bool      | 标明下方的位置和姿态数据是否有效。为假时应忽略这两个数组。模型后端可根据实测关节角计算末端位姿。 |
| `position_m`          | float64[] | 有效时为三个坐标，例如 `[0.2,0.1,0.35]`。                                                        |
| `quaternion_xyzw`     | float64[] | 有效时为四个姿态分量。                                                                           |
| `joint_names`         | string[]  | 此帧实测关节名。名称集合必须与 info 一致。                                                       |
| `positions_rad`       | float64[] | 按本帧名字顺序排列的实测关节角，不是刚发出的目标值。                                             |
| `velocities_rad_s`    | float64[] | 可选实测关节速度，单位 rad/s；无数据时为空数组。                                                 |

例如 `joint_names=["j2","j1"]`、`positions_rad=[0.7,0.1]` 表示 j1 是 0.1 rad。即便驱动上报顺序改变，按名字配对结果也不会变。

### 1.3 关节与末端的反馈流和命令流

| 接口                   | 消息            | 适用场景                                                             |
| ---------------------- | --------------- | -------------------------------------------------------------------- |
| `arm/joint_states`     | JointState      | 显示关节曲线或机器人模型。不含驱动、控制权和故障状态。               |
| `arm/end_pose`         | Pose            | 读取末端位置与姿态，参考系由设备说明约定。                           |
| `arm/end_pose_stamped` | PoseStamped     | 记录带有采集时间和参考系的末端轨迹。                                 |
| `arm/joint_command`    | 输入 JointState | 已有的关节命令流。它不是带运行编号的 `arm/move_joints`。             |
| `arm/pos_command`      | 输入 Pose       | 已有的末端命令流。它不能代替带路径类型和状态查询的 `arm/move_pose`。 |

下表列出各消息的字段。部分字段的名称与 `ArmState` 不同。

| 消息        | 字段及含义                                                                                                                                                                                                            |
| ----------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Time        | `sec` 整秒，`nanosec` 是这一秒内的纳秒数，范围 0 到 999999999。例：`{sec: 12, nanosec: 500000000}` 表示 12.5 秒。                                                                                                     |
| Header      | `stamp` 是 Time 类型的时间戳；`frame_id` 是参考系名。图像的 `frame_id` 标识相机光学坐标系。                                                                                                                           |
| JointState  | `header` 记录时间与参考系；`name[]` 是关节名；`position[]` 是位置；`velocity[]` 是速度；`effort[]` 是力矩或力。旋转关节用 rad、rad/s、N·m，移动关节用 m、m/s、N。各非空数组和名字等长。不要把米写进 `positions_rad`。 |
| Pose        | `position.x/y/z` 是三个坐标（米）；`orientation.x/y/z/w` 是单位四元数。                                                                                                                                               |
| PoseStamped | `header` 提供时间与参考系，`pose` 是上一行的 Pose。                                                                                                                                                                   |

### 1.4 `arm/enable` 和 `arm/stop`：使能与停止

`arm/enable` 请求 `enabled: bool`。`true` 请求使能，`false` 请求失能。返回通用响应及 `confirmed: bool`，表示实测驱动状态与请求一致。重复发送 true 不会切换到失能，也不应借此清故障或发运动指令。

`arm/stop` 是空请求，作用于整台机械臂和排队的运动，**不是硬件急停**。返回通用响应加四个布尔字段：

| 字段                   | 含义                                                         |
| ---------------------- | ------------------------------------------------------------ |
| `accepted`             | 控制器是否接受了停止请求。                                   |
| `stationary_confirmed` | 实测是否已静止。                                             |
| `queue_cleared`        | 是否确认队列里没有稍后还会启动的动作。                       |
| `stopped`              | 仅在机械臂已静止且队列已清空时为真。任一项无法确认时返回假。 |

### 1.5 `arm/solve_ik`：逆运动学求解（不执行运动）

请求为 `frame_id: string`、`position_m: float64[3]`、`quaternion_xyzw: float64[4]`。目标位姿对应 `arm/info` 中声明的受控点。接口返回通用响应、`joint_names: string[]` 和对应的 `positions_rad: float64[]`。求解成功表示至少有一组关节角符合目标位姿，不保证运动路径无碰撞，也不保证控制器执行时采用同一组解。

<a id="motion"></a>

## 2. 机械臂运动指令与执行结果

### 2.1 三类运动的公共字段

关节运动、位姿运动和轨迹执行使用相同的响应结构。每种请求都包含下表中的公共字段，以及第 2.2 至 2.4 节中对应的目标字段。

| 请求字段                          | 类型    | 填写规则                                                                                         |
| --------------------------------- | ------- | ------------------------------------------------------------------------------------------------ |
| `request_id`                      | string  | 调用方为每次新动作分配的唯一非空编号，仅在重传同一请求时复用。                                   |
| `deadline_unix_s`                 | float64 | 指令下发的截止时间（Unix 秒），须在未来 300 秒以内。此字段不限制运动时长。                       |
| `expected_instance_id`            | string  | 最近读取的驱动实例编号。若已填写且与当前编号不符，驱动应拒绝执行，防止重启后误用旧请求。         |
| `expected_configuration_revision` | string  | 最近读取的控制配置版本。若已填写且版本不符，驱动应拒绝执行，防止坐标系等配置变化后误用旧目标。   |
| `speed_scale`                     | float64 | 大于 0、最多 1。0.2 表示速度比例，不是 0.2 m/s。已按速度要求分配好时间的轨迹传 1，不能二次缩放。 |

| 响应字段        | 类型         | 含义                                               |
| --------------- | ------------ | -------------------------------------------------- |
| `ok`、`message` | bool、string | 通用响应。                                         |
| `accepted`      | bool         | 是否接受了运动请求。不是到位证明。                 |
| `run_id`        | string       | 设备给这次执行分配的唯一编号，之后用它查询或取消。 |
| `state`         | string       | 动作的执行状态，取值见第 2.5 节。                  |
| `outcome`       | string       | 结果是否已确认，枚举见 2.5。                       |

### 2.2 `arm/move_joints`：按关节角运动

专有请求字段 `joint_names: string[]`、`positions_rad: float64[]`。每个受控关节必须恰好出现一次，按名字配对，拒绝非有限数和越界目标。用于准备位、观察位和回位。

```json
{
  "request_id": "demo-joints-001",
  "deadline_unix_s": 1893456005.0,
  "expected_instance_id": "arm-boot-42",
  "expected_configuration_revision": "cfg-3",
  "joint_names": ["j1", "j2"],
  "positions_rad": [0.1, 0.7],
  "speed_scale": 0.1
}
```

上例假设提交时的 Unix 时间为 1893456000 秒，下发期限为 5 秒。实际请求须根据当前时间计算截止时间。运动服务会将工位文件中的 `joints_rad` 转换为原语请求中的 `positions_rad`。

### 2.3 `arm/move_pose`：按末端位姿运动

| 专有请求字段          | 类型      | 含义                                                                                                                             |
| --------------------- | --------- | -------------------------------------------------------------------------------------------------------------------------------- |
| `frame_id`            | string    | 描述目标位姿的参考系，通常为机械臂基座坐标系。                                                                                   |
| `controlled_frame_id` | string    | 需要到达目标位姿的受控点坐标系，应与 `arm/info` 的声明一致。                                                                     |
| `position_m`          | float64[] | 三个位置分量。                                                                                                                   |
| `quaternion_xyzw`     | float64[] | 四个姿态分量。                                                                                                                   |
| `path_type`           | string    | `CONTROLLER_PTP` 只指定终点，控制器决定路径；`CARTESIAN_LINEAR` 要求受控点走直线。不支持直线时必须拒绝，不得自行改为点到点运动。 |

例如从 `[0.2,0.1,0.36]` 下降到 `[0.2,0.1,0.16]`，保持姿态、X、Y 不变，选择直线运动。仅指定起点和终点，无法保证中间路径为直线。

### 2.4 `arm/execute_trajectory`：按时间执行关节轨迹

专有字段 `trajectory: JointTrajectory` 包含整条轨迹。与逐次下发单点运动不同，轨迹为每个目标点指定了相对于起点的到达时间。

| 内部字段                 | 类型                   | 含义                                                                               |
| ------------------------ | ---------------------- | ---------------------------------------------------------------------------------- |
| `trajectory.header`      | Header                 | 整条轨迹的时间参考和参考系。开始时刻的解释要与驱动一致。                           |
| `trajectory.joint_names` | string[]               | 下面每一行数据共用的关节顺序。                                                     |
| `trajectory.points`      | JointTrajectoryPoint[] | 非空轨迹点列表，时间严格递增。                                                     |
| `positions`              | float64[]              | 每个关节在该点的位置，必须完整。                                                   |
| `velocities`             | float64[]              | 该点速度，可空。                                                                   |
| `accelerations`          | float64[]              | 该点加速度，可空。旋转关节单位 rad/s²。                                            |
| `effort`                 | float64[]              | 可选的力矩或力，不是速度。驱动不支持时拒绝有此要求的轨迹。                         |
| `time_from_start`        | Duration               | 从轨迹开始算的累计时间。`sec` 为整秒，`nanosec` 为不足一秒的纳秒。第一点可以是 0。 |

例如两个点分别在 0.4 秒和 1.0 秒到达，第二段用时 0.6 秒。每个非空数组都必须与关节数量一致。驱动要遵守时间和插值要求，不能忽略不支持的字段。

### 2.5 运动状态查询与完成判定

查询接口：`arm/move_joints/status`、`arm/move_pose/status`、`arm/execute_trajectory/status`。查询接口须与提交的运动类型一致。请求中的 `run_id` 和 `request_id` 只填写一项，另一项留空，例如 `{"run_id":"r-17","request_id":""}`。若提交时连接中断，未收到 `run_id`，可使用原 `request_id` 查询。

响应为通用响应及以下字段：

| 字段                 | 含义                                                                                                       |
| -------------------- | ---------------------------------------------------------------------------------------------------------- |
| `known: bool`        | 是否找到对应的执行记录。返回 false 不能证明机械臂未执行该动作。                                            |
| `run_id: string`     | 设备侧执行编号，要与提交结果一致。                                                                         |
| `request_id: string` | 调用方最初的请求编号。                                                                                     |
| `state: string`      | `PENDING` 等待执行，`RUNNING` 执行中，`SUCCEEDED` 成功，`FAILED` 失败，`CANCELED` 已取消，`TIMEOUT` 超时。 |
| `outcome: string`    | `PENDING_RESULT` 还没结束，`CONFIRMED` 结果已确认，`INDETERMINATE` 无法确定结果。                          |

**示例：** `FAILED + CONFIRMED` 表示已确认执行失败。只有编号匹配、`known=true` 且 `SUCCEEDED + CONFIRMED` 才能确认成功；运动服务还会读实测状态确认到位和静止。

相同请求编号、相同参数的重复提交只返回已保留的任务；同一编号换参数必须拒绝。执行中的记录不能清除。完成记录至少保留至“下发截止时间”和“完成后 60 秒”中较晚的那个时间。存储空间不足时应拒绝新任务，保留未到期记录。结果未知或记录缺失时，不得更换编号重复下发。

### 2.6 取消指定运动

`arm/move_joints/cancel`、`arm/move_pose/cancel`、`arm/execute_trajectory/cancel` 的请求与对应 status 相同：`run_id` 和 `request_id` 二选一。响应为通用响应加 `accepted: bool`（是否接受取消）、`stopped: bool`（目标动作是否已停）、`state: string`（目标动作当前状态）。取消后应通过对应的 `status` 接口确认最终结果。重复取消或编号不存在时，不得中断其他动作。

<a id="camera"></a>

## 3. 相机采集与标定数据

### 3.1 `camera/capture`：采集彩色图与可选的对齐深度图

请求字段 `require_depth` 为布尔值。固定平面抓取时传入 `{"require_depth":false}`，只采集彩色图。使用深度估计物体位置时设为 `true`，驱动须同时返回与彩色图对齐的深度图。深度图缺失或未对齐时，驱动须返回失败。

响应为通用响应加以下字段：

| 字段                      | 类型       | 含义                                                                                           |
| ------------------------- | ---------- | ---------------------------------------------------------------------------------------------- |
| `sensor_id`               | string     | 相机标识，用于核对标定数据是否属于当前相机。                                                   |
| `sample_id`               | string     | 本次采集的唯一标识。重复返回同一帧时须保留原标识。                                             |
| `calibration_revision`    | string     | 标定版本。分辨率、图像校正方式或标定参数发生变化时须更新。                                     |
| `images.rgb`              | Image      | 校正后的彩色或灰度图，用于检测。                                                               |
| `images.depth`            | Image      | 与彩色图逐像素对齐的深度图。只请求彩色图时留空。                                               |
| `depth_valid`             | bool       | 是否提供有效深度图。为真也不保证每个像素都有深度。                                             |
| `camera_info`             | CameraInfo | 同一张彩色图的内参、尺寸和时间信息。                                                           |
| `timestamp_uncertainty_s` | float64    | 采集时间的误差上限（秒），包含时钟误差和彩色图与深度图的采集时间差。                           |
| `age_s`                   | float64    | 采集到返回之间的时间间隔（秒）。例如 0.08 表示已过去 80 毫秒。读取缓存的时刻不能代替采集时间。 |

**示例：** 检测框中心为像素 (320, 240) 时，读取对齐深度图中的 `depth[240, 320]`。数值 0.62 表示该点沿相机光轴的深度为 62 cm，并非机械臂的下降距离。规划服务先用内参还原三维坐标，再通过外参将其转换到机械臂基座坐标系。

### 3.2 单帧快照、图像流与标定参数

| 接口                                       | 请求和返回                                                                                                                                                                                                                                                                                    |
| ------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `camera/snapshot`、`camera/depth_snapshot` | 空请求，分别返回 `image: Image` 彩色图或深度图，没有通用响应包装。两次请求不保证同步。                                                                                                                                                                                                        |
| `camera/rgb`、`camera/depth`               | 分别连续推送 Image，适合预览。                                                                                                                                                                                                                                                                |
| `camera/intrinsics`                        | 推送 CameraInfo，描述相机如何把空间点投影成像素。                                                                                                                                                                                                                                             |
| `camera/extrinsics`                        | 推送 TransformStamped，描述两个坐标系的相对位置。`header.frame_id` 是父系，`child_frame_id` 是子系，`header.stamp` 是时间。`transform.translation` 的 x、y、z 是子系原点在父系中的坐标（米），`transform.rotation` 的 x、y、z、w 表示子系在父系中的姿态。检查父子系是否正是需要的相机和基座。 |

### 3.3 Image 与 CameraInfo 的字段说明

两种消息都有 `header.stamp.sec`（整秒）、`header.stamp.nanosec`（剩余纳秒）、`header.frame_id`（坐标系名）、`width` 和 `height`（像素列数和行数，uint32）。在 capture 中使用彩色相机光学坐标系、相同的 Unix 采集时间和尺寸。光学坐标的 X 朝右、Y 朝下、Z 朝镜头前方。

| Image 其余字段        | 用途                                                                                                                         |
| --------------------- | ---------------------------------------------------------------------------------------------------------------------------- |
| `encoding: string`    | capture 彩色图用 `rgb8`、`bgr8` 或灰度 `mono8`；深度用 `32FC1`，每像素一个 32 位浮点数，单位米，非有限数或不大于零的值无效。 |
| `is_bigendian: uint8` | 0 表示小端，1 表示大端。读取多字节深度时要按此顺序解码。                                                                     |
| `step: uint32`        | 每行实际占用字节数，含可能的行尾填充。                                                                                       |
| `data: uint8[]`       | 图像字节，长度应为 step × height。                                                                                           |

| CameraInfo 其余字段                         | 用途                                                                                    |
| ------------------------------------------- | --------------------------------------------------------------------------------------- |
| `distortion_model: string`、`d: float64[]`  | 镜头畸变模型名及其系数，顺序取决于模型。不要对已校正图像重复去畸变。                    |
| `k: float64[9]`                             | 原始图像的 3×3 内参，按行展开。下标 0、4 是焦距 fx、fy，2、5 是主点 cx、cy，单位像素。  |
| `r: float64[9]`                             | 校正用的 3×3 旋转矩阵，不是相机到机械臂的外参。                                         |
| `p: float64[12]`                            | 校正图的 3×4 投影矩阵。焦距在 0、5，主点在 2、6。要使用与当前图像匹配的内参。           |
| `binning_x`、`binning_y`                    | uint32，横向和纵向每几个像素合并成一个，0 等同于 1。                                    |
| `roi.x_offset`、`roi.y_offset`              | uint32，裁剪区左上角相对整图的水平、垂直偏移。                                          |
| `roi.width`、`roi.height`、`roi.do_rectify` | 宽高为 uint32，单位像素；区域全零表示整图。最后一个布尔值说明是否还需计算校正后的区域。 |

<a id="gripper"></a>

## 4. 夹爪控制与夹持反馈

### 4.1 `gripper/info`：可调参数与工作范围

空请求，返回通用响应和以下字段。更换指尖或调整行程后，应重新读取夹爪的能力和工作范围。

| 字段                                           | 含义                                                                              |
| ---------------------------------------------- | --------------------------------------------------------------------------------- |
| `grip_effort_configurable`                     | bool，夹紧时能否单独指定力度。                                                    |
| `move_speed_configurable`                      | bool，调整到某个宽度时能否指定速度。                                              |
| `grip_speed_configurable`                      | bool，夹紧时能否指定速度。                                                        |
| `open_speed_configurable`                      | bool，张开时能否指定速度。                                                        |
| `opening_width_range_valid`                    | bool，是否知道当前两指之间实际可用的开口范围。                                    |
| `min_opening_width_m`、`max_opening_width_m`   | float64，最小和最大净开口，单位米。最小值不一定是零。范围无效时忽略两者。         |
| `gripping_force_range_valid`                   | bool，是否知道每个夹持面的法向力范围。                                            |
| `min_gripping_force_n`、`max_gripping_force_n` | float64，每个夹持面可达到的最小和最大力，单位牛顿。范围无效时忽略。不是当前的力。 |
| `grip_with_expected_object_width_supported`    | bool，能否提供预计物宽作为夹取条件。                                              |
| `grip_without_expected_object_width_supported` | bool，能否在不知道物宽的情况下夹取。                                              |

使用 `gripper/grip` 时，最后两项至少有一项为真。若设备要求提供预计物宽，规划服务须给出以米为单位的物体宽度，不能直接使用检测框的像素宽度。

### 4.2 夹爪动作与请求参数

以下四个动作均返回通用响应。

| 接口           | 请求字段及含义                                                                                                                                                                                                 |
| -------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `gripper/open` | `relative_speed: float64`。张开到已知最大开口，范围未知时用驱动设置的张开位置。                                                                                                                                |
| `gripper/move` | `opening_width_m: float64` 是目标净开口，`relative_speed` 是移动速度比例。用于预张开，不是夹紧。                                                                                                               |
| `gripper/grip` | `relative_effort: float64` 是夹紧力度比例，`relative_speed` 是夹紧速度比例。`expected_object_width_valid: bool` 表示是否提供预计物宽；为真时 `expected_object_width_m: float64` 是物宽（米），为假时忽略该值。 |
| `gripper/stop` | 空请求。停止开合动作，不代表张开、断电或保证维持夹持力。                                                                                                                                                       |

速度和力度都在 [0,1] 之间。**0 表示使用此操作的配置默认值**，不代表零速度、零力度或沿用上一次设定。非零值要求相应的 configurable 为真。0.4 不是 0.4 牛顿，两台设备的 0.4 也可能不同。遇到不支持的设置、负宽度或超出已知行程的请求，应明确拒绝。

例如，预计积木宽 5 cm，希望用默认速度夹取：

```json
{"relative_effort":0.4,"relative_speed":0.0,"expected_object_width_valid":true,"expected_object_width_m":0.05}
```

示例中的 5 cm 是预计物宽，并非夹爪的目标开口。框架仍需读取夹持反馈，确认指尖与物体已建立接触。

### 4.3 `gripper/get_state` 和 `gripper/state`

`gripper/get_state` 使用空请求，返回通用响应、`faults: string[]`（故障列表）及 `state: GripperState`。`gripper/state` 直接推送下表所示的 GripperState 消息。

| 字段                         | 含义                                               |
| ---------------------------- | -------------------------------------------------- |
| `stamp.sec`、`stamp.nanosec` | 本轮采集开始的 Unix 整秒和剩余纳秒。全零表示未知。 |
| `opening_width_valid: bool`  | 本次开口测量是否可信。                             |
| `opening_width_m: float64`   | 实测净开口，非负，单位米。无效时忽略。             |
| `grasp_state: uint8`         | 0 未知，1 未夹持，2 已夹持，3 正在打滑。           |
| `motion_state: uint8`        | 0 未知，1 正在开合，2 已停。                       |

例如，`motion_state=2` 且 `grasp_state=1` 表示夹爪已停止开合，但未夹持物体。打滑或状态未知时，不得按空爪处理。指令受理成功或开口宽度保持不变，都不能代替接触和运动反馈。

<a id="hand"></a>

## 5. 灵巧手的关节控制与手指控制

### 5.1 `hand/info`：可控轴及其运动范围

空请求，返回通用响应和 `joints: JointInfo[]`。每一项代表一个可控轴。一个手指可能有多个轴。

| 字段                  | 取值和含义                                                                                                                                          |
| --------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| `name: string`        | 可控轴的唯一名称，配置手型时须原样使用。所属手指由 `finger` 字段指定。                                                                              |
| `finger: string`      | `thumb` 拇指、`index` 食指、`middle` 中指、`ring` 无名指、`pinky` 小指。未映射到手指的轴用空串。                                                    |
| `type: string`        | `bend` 从伸直到弯曲；`sway` 从小指侧到拇指侧；`oppose` 从拇指中立到完全对掌；`other` 看说明。每一组前者是 0，后者是 1，左右手都按自身解剖方向解释。 |
| `joint_index: uint8`  | 沿掌心至指尖的方向从 0 开始编号。单轴手指填 0。                                                                                                     |
| `description: string` | 描述轴的位置和运动方式。`type=other` 时须说明 0 和 1 对应的运动端点；`finger` 为空时须注明控制部位。                                                |

### 5.2 按轴与按手指控制的请求和反馈

以弯曲食指为例，若 `hand/info` 返回的食指弯曲轴名称为 `axis_2`，按轴控制时可直接指定该轴：

```json
{"targets":[{"name":"axis_2","value":0.35}]}
```

按手指控制时，只需指定手指和运动类型，由驱动将动作映射到相应的轴：

```json
{"targets":[{"finger":"index","type":"bend","value":0.35}]}
```

前者每项是 JointValue，键为 `name`；后者每项是 FingerValue，键为 `finger` 和 `type`。`value: float64` 在 [0,1] 之间，具体含义由接口决定。0.35 不是 35 度。

| 按轴                           | 按手指                          | 数组字段和 value 的含义                                      |
| ------------------------------ | ------------------------------- | ------------------------------------------------------------ |
| `hand/move_joint`              | `hand/move_finger`              | 请求 `targets`：目标位置。只改变列出的项，其他保持。         |
| `hand/set_joint_speed_limits`  | `hand/set_finger_speed_limits`  | 请求 `limits`：速度上限比例。                                |
| `hand/set_joint_torque_limits` | `hand/set_finger_torque_limits` | 请求 `limits`：力矩上限比例，不是实测接触力。                |
| `hand/state_joint`             | `hand/state_finger`             | 直接推送 `joints` 或 `fingers`：实测位置，没有通用响应包装。 |

前三行返回通用响应。移动表示已下发，设置上限表示限制已应用。抓取技能使用按轴定义的手型，因此只实现 move_finger 还不能执行这些手型。

### 5.3 `hand/get_state`：按需读取灵巧手状态

空请求。返回通用响应和下列字段。关节位置、运动状态、故障状态或采集时间无法可靠读取时，驱动应返回 `ok=false`。此时不得依据默认值判断手已停稳。

| 响应字段               | 类型           | 含义                                                                                                                                   |
| ---------------------- | -------------- | -------------------------------------------------------------------------------------------------------------------------------------- |
| `state.joints`         | JointValue[]   | 与 `hand/state_joint` 复用相同的 JointState 消息。`hand/info` 中每个轴恰好出现一次；`name` 是轴名，`value` 是 [0,1] 范围内的实测位置。 |
| `sampled_at_unix_s`    | float64        | 本轮采集开始的 Unix 时间，单位秒。                                                                                                     |
| `moving`               | bool           | 任一轴仍在运动时为真。停稳不等于已抓住。                                                                                               |
| `faults`               | string[]       | 当前设备故障，空数组表示未报告故障。                                                                                                   |
| `contact_forces_valid` | bool           | 是否有可信的接触力测量。为假时 `contacts` 必须为空，不代表实测力为零。                                                                 |
| `contacts`             | ContactForce[] | 独立接触点列表。测量有效但数组为空表示未检测到接触。                                                                                   |
| `contacts[].name`      | string         | 接触点的非空唯一标识，同一设备配置下保持稳定。                                                                                         |
| `contacts[].force_n`   | float64        | 实测法向接触力，单位牛顿，须为非负有限值。不得直接传入原始传感器计数、电流或力矩限值。                                                 |

以下示例表示两轴已停稳，两个接触点的力均超过 1 N：

```json
{
  "ok":true, "message":"",
  "state":{"joints":[{"name":"axis_2","value":0.42},{"name":"axis_4","value":0.56}]},
  "moving":false, "faults":[], "sampled_at_unix_s":1893456000.125,
  "contact_forces_valid":true,
  "contacts":[{"name":"pad_a","force_n":1.2},{"name":"pad_b","force_n":1.1}]
}
```

若设备不支持接触力测量，可使用经过标定的关节受阻区间 `joint_bands`。空握和持物时的位置明显重叠时，不能仅靠关节位置可靠判断持物。

<a id="model"></a>

## 6. 驱动生命周期

`arm/driver`、`camera/driver`、`hand/driver` 使用相同的请求和响应。请求 `command: uint8` 取 0 初始化、1 激活、2 停用、3 关闭；`config_json: string` 为序列化的驱动配置。响应 `ok: bool` 表示是否成功，`state: string` 是当前生命周期状态，`error: string` 说明失败原因。激活驱动并不等于使能电机。

机器人模型属于本体部署文件，不是原语。模型轨迹后端的文件配置见[抓取配置教程](GRASP_CONFIGURATION-zh.md)。

## 7. 接口调用示例：桌面积木抓取

以下示例采用原生运动后端、平面标定和平行夹爪。各阶段根据实测反馈判断能否继续执行。

| 执行阶段   | 主要接口                                                                                       | 确认依据                                                                             |
| ---------- | ---------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------ |
| 设备检查   | `arm/info`、`arm/get_state`、`gripper/info`、`gripper/get_state`，按需调用 `arm/enable`        | 设备支持所需动作，机械臂已就绪且静止，夹爪空载、无故障。                             |
| 移至观察位 | 按需调用 `arm/move_joints`，通过对应的 `status` 和 `arm/get_state` 检查结果                    | 机械臂已静止，实测关节角与示教值的偏差在允许范围内。                                 |
| 目标定位   | `camera/capture`                                                                               | 图像采集时间和标定版本有效。检测服务给出积木边框，规划服务将像素位置转换为基座坐标。 |
| 运动预检查 | 按需调用 `arm/solve_ik`                                                                        | 目标位姿有可用关节解。原生后端的端点检查不保证整条路径无碰撞。                       |
| 接近与夹取 | `gripper/open` 或 `gripper/move` 预张开，`arm/move_pose` 接近并下降，到位后调用 `gripper/grip` | `gripper/get_state` 返回的实测状态确认夹爪已停稳且已夹持物体。                       |
| 撤离与抬升 | `arm/move_pose`、`arm/get_state`、`gripper/get_state`                                          | 机械臂已到达抬升目标，夹爪仍保持夹持。`auto_place: false` 时，任务在此结束。         |
| 自动放置   | `auto_place: true` 时，`arm/move_pose` 移至默认放置点，`gripper/open` 释放物体                 | `gripper/get_state` 确认夹爪已停止开合且不再持物。                                   |
| 空手回位   | 按需先撤离，再调用 `arm/move_joints` 回到 `home`                                               | 对应的 `status` 确认动作成功，`arm/get_state` 确认关节到位且机械臂静止。             |

若出现反馈过期、动作结果未知或夹持状态无法确认等情况，应停止后续步骤，先核实原任务和设备状态。
