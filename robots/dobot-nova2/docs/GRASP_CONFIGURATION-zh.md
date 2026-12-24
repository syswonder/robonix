# 抓取配置教程：从抓起一块积木到放进收纳盒

假设桌上有一块长方形积木。你希望机械臂先移到不挡相机的位置，看清积木，沿较窄的一边夹住它，向上抬起。先把这一步调通，再让它把积木放到收纳盒并回位。

本文假设设备已接通。如果还没选运动后端，请先看[设备接入指南](DEVICE_INTEGRATION-zh.md)。写驱动时请查[原语字段手册](PRIMITIVE_CONTRACTS-zh.md)。

**所有坐标、角度和速度都是讲解用的数字，不是可以直接下发的目标。** 真机要用自己的示教数据和标定文件。示例用米、弧度和秒，带 `_deg` 或 `_mm` 的字段例外。

## 1. 执行策略

抓取方式和执行策略统一写在 `grasp_profiles.yaml` 中。每个方案的 `execution` 独立生效。部署清单只选择默认方案和绑定设备、服务及文件路径，不再填写这些策略。

| 你说“抓取积木”              | 实际执行                                         | 最后停在哪里               |
| --------------------------- | ------------------------------------------------ | -------------------------- |
| `auto_place: false`（默认） | 抓住、撤离、抬升、确认持物                       | 停在抬升后的地点，保持夹持 |
| `auto_place: true`          | 以上步骤，再移动到默认地点、释放、确认空手、回位 | 停在 `home` 的关节角上     |

初次调试建议先关闭自动放置，验证夹持和抬升。以下内容放在单个方案内，与 `strategy` 同级：

```yaml
execution:
  auto_enable_arm: false
  arm_enable_timeout_s: 10.0
  auto_place: false
  default_place_destination: 收纳盒
```

`auto_enable_arm` 默认关闭。开启后，仅在抓取开始时对满足条件但未使能的机械臂请求一次使能。`arm_enable_timeout_s` 是等待使能确认的时间，默认 10 秒，范围 0.1 至 60 秒。`auto_place` 默认关闭。未填写 `execution` 时使用这些默认值。旧部署应先从 `pick.config` 移除这四个字段，避免存在两个配置来源。

关闭时默认地点可以不填。开启时，`收纳盒` 必须能在放置地点文件中找到，且工位必须配置 `home`。这时只调用一次 `pick`，不再追加 `place` 或 `home`。放置失败不会继续回位，也不会重新抓一遍。

临时指定其他地点时，先用 `auto_place: false` 完成抓取，再单独下发 `place`。独立放置完成后停在释放位或配置的撤离位，不自动回位。要回位，再单独调用 `home`。持物时 `home` 会拒绝执行，不会自行松爪。修改部署文件后，确认设备没有任务且末端空载，再重启相关组件。

## 2. 配置文件分工

| 想改什么                                               | 去哪里改                                      |
| ------------------------------------------------------ | --------------------------------------------- |
| 更换相机、修改检测模型                                 | `robonix_manifest.yaml` 中对应组件的 `config` |
| 换工作空间、准备位文件、标定、放置地点文件             | `workcell.yaml`                               |
| 调整观察位和回位共用的关节角                           | `ready_pose.json`                             |
| 调整收纳盒的位置和释放高度                             | `places.json`                                 |
| 抓取方向、抬升距离、速度、自动使能、自动放置和默认地点 | `grasp_profiles.yaml` 里选中的一组参数        |
| 画面中一个像素对应桌面上的哪个位置                     | 实测导出的标定文件；不要手填猜测值            |

文件名可以改，关键是路径要对。下文假设文件都在部署根目录下的 `config` 中。相对路径从部署根目录解析，不是从 YAML 所在目录解析。

在检测、抓取规划、运动这三个服务以及 Pick 的 `config` 中填同一个 `workcell_path`。另外，**抓取规划服务和 Pick** 还要使用同一个 `profiles_path` 和默认方案名：

```yaml
workcell_path: config/workcell.yaml
profiles_path: config/grasp_profiles.yaml
default_profile_id: tabletop
```

`tabletop` 就是下面 `profiles` 中一组参数的名字。聊天时不用说这个名字。用 `destinations` 可以查当前默认方案、可用方案、放置地点和自动执行的步骤。

## 3. 机械臂从哪里看？最后回哪里？

**准备位**是一组示教好的关节角。**观察位**是拍照前去的位置。**Home** 是放下物体后返回的位置。这三个名字可以指向同一组角度。

### 第一步：记录关节角

用设备的示教方式把机械臂调整到一个不挡镜头、远离桌面和障碍物的位置。静止后读取 `arm/get_state`，将 `state.positions_rad` 写成准备位文件中的 `joints_rad`。下面以四个关节为例：

```json
{
  "joint_names": ["q1", "q2", "q3", "q4"],
  "joints_rad": [0.1, -0.2, 0.3, 0.4]
}
```

只需要关节角，**不用再抄 XYZ 和四元数**。`joint_names` 可省略，省略时必须按 `arm/info` 的关节顺序填写。如果示教软件给的是度数，先乘以 π/180。例如 90° 对应约 1.5708 rad。不要把 270° 擅自改为 −90°，两者可能对应不同的回位路径。

### 第二步：写工位文件

下面是一份原生运动后端的 `workcell.yaml` 示例。`frame_id` 和 `controlled_frame_id` 要分别对应 `arm/info` 的 `base_frame_id` 和 `controlled_frame_id`。

```yaml
frame_id: base
controlled_frame_id: flange
motion_backend: native_pose
allow_native_pose: true
calibration_path: config/plane.json
ready_pose_path: config/ready_pose.json
place_locations_path: config/places.json
named_poses:
  ready: ready
  observe: ready
  home: ready
workspace_m:
  min: [-0.45, -0.25, 0.10]
  max: [0.45, 0.45, 0.65]
maximum_speed_scale: 0.20
motion_timeout_s: 60
position_tolerance_m: 0.0015
orientation_tolerance_deg: 1.5
joint_tolerance_rad: 0.0087
```

右边的 `ready` 表示引用 `ready_pose_path` 文件，不是又一组坐标。`workspace_m` 依次给出基座坐标系下 X、Y、Z 的上下界。`joint_tolerance_rad` 是关节到位允许误差，0.0087 rad 约为 0.5°。位置和姿态误差用于抓取等笛卡尔运动。

如果观察位离物体太近，想让它单独往旁边让一让，就把上面的 `named_poses` 换成：

```yaml
named_poses:
  ready: ready
  observe:
    joints_rad: [0.2, -0.4, 0.6, 0.1]
  home: ready
```

命名位始终按关节目标执行。原生后端用 `arm/move_joints`，模型后端把关节目标规划成轨迹。中间确实需要抬升时，仍会用直线段。没有存储命名位的笛卡尔坐标，不代表不用检查真实运动：示教时要验证终点和经过的整条路径。

### 可选：配置模型轨迹后端

仅使用原生控制器时，不需要本节配置。使用模型轨迹时，在 `workcell.yaml` 中填写以下内容：

```yaml
motion_backend: model_trajectory
robot_model:
  format: mjcf
  path: model/workcell.xml
  tool_site: tcp
  joint_names: [j1, j2, j3, j4, j5, j6]
  collision_model_complete: false
  payload_body: tool
```

`path` 相对于本体根目录。使用 URDF 时改为 `format: urdf` 和实际路径，将 `tool_site` 换成 `tip_link`，可用 `tool_offset_m: [0, 0, 0.12]` 表示连杆坐标系下 12 cm 的工具偏移。不要重复计入模型已包含的偏移。

`joint_names` 顺序必须与 `arm/info` 一致；省略时使用准备位文件的关节名称。`velocity_limits` 和 `acceleration_limits` 可按相同顺序设置各关节速度和加速度上限。启用持物规划还需指定安装负载的 `payload_body`，并在抓取方案中提供 `attached_box_m`（包围盒完整长宽高，单位米）。

示例默认禁止执行。只有核实模型包含实际机械臂、末端及工位碰撞几何后，才可将 `collision_model_complete` 设为 true。模型文件不会自动反映现实中移动的障碍物。修改模型后须在设备空载、静止时重启服务。

## 4. 第一套方案：桌面垂抓

适合高度相近、放在同一平面上的物体。相机可以只提供彩色图。先完成平面标定，再将导出的文件放到 `calibration_path`。下面是 `grasp_profiles.yaml` 的完整起点：

```yaml
profiles:
  tabletop:
    execution:
      auto_enable_arm: false
      arm_enable_timeout_s: 10.0
      auto_place: false
      default_place_destination: 收纳盒
    strategy: planar_top
    localization: planar
    geometry: rectangle
    observation_pose: observe
    approach: {mode: vertical}
    approach_height_m: 0.20
    speed_scale: 0.15
    vertical_speed_scale: 0.08
    vertical_tolerance_deg: 2
    maximum_calibration_error_m: 0.005
    observation_validity_s: 60
    tool_axis_offset_deg: 0
    tool_alignment_confirmed: false
    tool_timeout_s: 7
    end_effector: {kind: gripper}
    minimum_motion_check: endpoint_only
    verification: {mode: feedback}
    recovery: {max_attempts: 1, retry_on: []}
    release_retreat: true
```

示例把 `tool_alignment_confirmed` 留在 `false`，此时框架会拒绝加载这套抓取配置。先用示教工具在安全高度核对实际工具轴，再填入正确偏角并改成 `true`。不能用开启这个字段代替核对。

**怎么读这几行？**

- `observation_pose: observe` 对应工位里左边的 `observe`。填空字符串表示在当前位置观察。可用 `observation_poses: [observe, observe_side]` 配置多个已示教观察位，找不到目标时依次换位。
- `localization` 决定物体在哪里。`planar` 用像素映射算 X、Y，Z 取示教抓取平面。`rgbd` 从配准深度和相机外参算三维位置。
- `geometry` 决定如何利用检测结果。`rectangle` 适合能看清长短边的工件；只有普通水平框时，不要把框的方向当作物体朝向，可以用 `fixed_pose` 并指定工具姿态。
- `approach` 决定从哪里靠近。`vertical` 表示从上往下；`approach_height_m` 是接近前的距离，不是绝对 Z。假设抓取 Z 是 0.16 m，距离为 0.20 m，垂抓待夹位就是 0.36 m。
- `speed_scale` 管转移速度，`vertical_speed_scale` 管接近、撤离和补升。0.15 指速度比例，不是 0.15 m/s。都不能超过工位中的 `maximum_speed_scale`。
- `tool_axis_offset_deg` 用来修正工具的安装方向。目标对了但两指总偏同一个角度，先检查这里。方向每次都不一样则先检查识别结果，尤其是接近正方形的物体。
- `vertical_tolerance_deg` 是朝下姿态的角度容差。`maximum_calibration_error_m` 是能接受的标定误差上限。放宽它不会让标定更准。
- `observation_validity_s` 管这次识别结果能用多久；`tool_timeout_s` 管一次末端动作等多久。等待超时不代表物体已经释放。
- `verification.mode: feedback` 用末端实测反馈确认持物。`feedback_and_vision` 还要求检测服务做视觉复核。`max_attempts: 1` 表示只尝试一次。
- `endpoint_only` 只要求端点可达；需要沿路径做采样碰撞检查时，选模型后端并用 `sampled_collision`。原生后端不能提供这个保证。

**夹住后抬到哪儿？** 默认反向撤离。配置 `retreat_offsets_m` 可以指定相对抓取点的一串基座系偏移。撤离末端低于平面抓取 Z 加 `approach_height_m` 时，框架再沿基座 Z 轴补升；三维抓取改用 `clearance_height_m`。已达到高度则不重复抬升。关闭自动放置时就停在这里。

## 5. 积木往哪里放？

准备位和放置点是两类位置。回位要恢复机械臂的关节姿态；放置要把物体送到盒子上方，所以**放置点仍然用空间坐标**。

平面抓取的 `places.json` 可以这样写：

```json
{
  "收纳盒": {"xy_mm": [230, 120], "release_height_mm": 150}
}
```

这里单位是毫米。若示教抓取高度为 160 mm，释放时 Z 就是 160 + 150 = 310 mm。这个 150 既不是从抬升点继续上升的距离，也不是离盒底的距离。先核对盒沿高度和工具长度。`release_retreat: true` 表示松开后沿规划路径撤离。

三维抓取没有统一桌面高度，放置点应直接写基座系下的释放位姿。下面也可以用于平面抓取：

```json
{
  "收纳盒": {
    "pose": {
      "frame_id": "base",
      "position_m": [0.23, 0.12, 0.31],
      "quaternion_xyzw": [1, 0, 0, 0]
    }
  }
}
```

现在把 `profiles.tabletop.execution.auto_place` 改成 `true`，`default_place_destination` 填 `收纳盒`。正常顺序是：观察、抓取、抬升、移到盒子上方、到释放位、松开、确认释放、按配置撤离、回位。最后一步失败也不应重新抓一次。

## 6. 同一套配置，换一种抓法

下面的片段都是对第 4 节 `tabletop` 条目的修改。复制这个条目、换一个名字，再替换对应字段；不要把片段当作完整文件。切换默认方案时，同时改抓取规划服务和 Pick 的 `default_profile_id`。

### 例 A：从侧面夹，先退出来再抬

```yaml
strategy: side_approach
approach:
  mode: direction
  direction_base: [1, 0, 0]
  orientation_xyzw: [0.5, 0.5, 0.5, 0.5]
retreat_offsets_m: [[-0.15, 0, 0], [-0.15, 0, 0.20]]
placement_approach_m: 0.12
placement: {approach_direction_base: [1, 0, 0]}
```

`[1, 0, 0]` 表示沿基座 X 正方向靠近。两个撤离点都相对于抓取点：第一步向 X 负方向退 15 cm，第二步保持这个 X 再上升 20 cm。不是再退 15 cm。实际夹持方向还取决于工具安装和指定的四元数。水平抓取必须有侧向空间；不要照搬垂抓时示教的工具高度。

### 例 B：物体高低不一，改用深度图

先确认相机能同时提供配准深度和颜色图，并在检测服务选择 `camera_protocol: standard`。在工位配置中增加 `calibrations: {depth: config/depth.json}`。这个文件应为真实标定得到的 `rgbd-extrinsics-v1` 外参，含相机内参、图像尺寸和安装关系。固定相机用 `T_base_camera`，腕部相机用 `T_tool_camera` 并配合曝光时刻工具位姿。

```yaml
strategy: depth_geometry
calibration: depth
localization: rgbd
geometry: surface
approach: {mode: surface_normal}
retreat_distance_m: 0.15
grasp_inset_m: 0.01
clearance_height_m: 0.40
placement_approach_m: 0.08
maximum_surface_tilt_deg: 25
maximum_object_span_m: 0.15
minimum_depth_points: 50
minimum_valid_depth_fraction: 0.7
minimum_plane_inlier_fraction: 0.8
plane_tolerance_m: 0.002
depth_range_m: [0.15, 2.0]
```

这一组参数让夹爪沿测得的表面法线接近。`clearance_height_m: 0.40` 是基座坐标系下的**绝对 Z**，不是再抬 40 cm。`grasp_inset_m` 是沿接近方向深入的距离。其余参数约束：表面最多倾斜 25°，目标跨度不超过 15 cm，至少有 50 个深度点，深度有效比例至少 70%，平面拟合内点比例至少 80%，平面容差 2 mm，有效深度在 0.15 到 2 m 之间。不能靠放宽阈值补出不存在的深度。

### 例 C：夹爪慢一点、轻一点

```yaml
end_effector:
  kind: gripper
  relative_speed: 0.3
  relative_effort: 0.2
  use_expected_width: true
expected_object_width_m: 0.045
```

先看 `gripper/info` 是否支持。0 表示使用设备默认值，不是完全不用力。0.2 是相对挡位，不等于 0.2 N，也不保证就是最大力的 20%。上例假设积木宽 45 mm，预期物宽不是让夹爪停在 45 mm。若设备不支持预期宽度，且允许直接闭合，就移除这两个宽度设置。

### 例 D：换成灵巧手，分两步握住

部署中同步选择 `end_effector_kind: hand` 和正确的反馈协议。下面假设 `hand/info` 的轴名是 `thumb` 与 `index`，0 表示伸直，1 表示完全弯曲。

```yaml
strategy: hand_envelop
geometry: envelop
end_effector:
  kind: hand
  preshape: open
  close: wrap
  release: open
  close_sequence: [half, wrap]
  tolerance: 0.05
  postures:
    open: {thumb: 0.0, index: 0.0}
    half: {thumb: 0.3, index: 0.3}
    wrap: {thumb: 1.0, index: 1.0}
  holding:
    mode: joint_bands
    joint_bands: {thumb: [0.45, 0.75], index: [0.50, 0.80]}
```

手先张开，接近物体，再半握、包住。怎么知道没抓空？先记录空握时和夹住目标时的实际关节读数，再找出能区分两者的区间。最后一步必须等于 `close` 指向的手型。没有实测数据不能直接套用这些区间。如果手能报告接触力，可以改成 `holding: {mode: contact, minimum_contacts: 2, minimum_force_n: 0.1}`；只有位置反馈时不能这样填。

## 7. 相机看的是哪个目标？

在检测服务的 `config` 里改 `backend`，不用换 Pick。两种检测都必须使用与相机和标定匹配的图像。

```yaml
backend: yolo
yolo_model_path: models/blocks.onnx
yolo_imgsz: 768
yolo_class_aliases_json: '{"绿色积木":"green_block"}'
selection: rightmost
min_confidence: 0.5
max_frame_age_s: 3.0
```

这是一个旋转框模型的例子。换模型要同时核对模型路径、输入分辨率和类别名。两块同色积木都被检测到时，`rightmost` 选右边那块；不允许有歧义时可用 `unique`。换成视觉语言模型时，把 `backend` 改为 `vlm`，确认运行环境提供了模型地址、模型名和凭据。只返回普通框的检测结果不能可靠地判断短边。

## 8. 第一次怎么试？

1. 不运动，先问：“查询当前默认抓取方案、自动放置设置和放置地点。”如果看到的名字不对，核对部署路径和两个默认方案名。
2. 只检测：“识别绿色积木，不要使能、移动或操作夹爪。”核对目标、标定范围和图像时间。`max_frame_age_s` 只管相机帧龄，和候选有效期不是一回事。
3. 先在仿真或已核验的空旷工位验证每段路径。真机操作前确认急停可用、工作区无人，保持监护。关闭自动放置后测试：“抓取绿色积木。”预期抬升后停止、仍持物。
4. “把当前物体放到收纳盒里。”确认释放后再说“机械臂回位”。不要在仍持物时重启。
5. 核对默认地点后开启自动放置。再次说“抓取绿色积木”，这次同一个任务应依次完成 `pick`、`place`、`home`。若结果未知，先检查实物和设备反馈，不要自动重发。技能重启后只按实时反馈判定负载，不需要清理历史记录。
