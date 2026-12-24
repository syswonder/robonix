# 云深处 山猫（Lynx S10）· Robonix 使用说明

本文保留硬件和通信协议资料。旧室内导航文件已清理，启动室外导航请按 [deploy/outdoor/README.md](deploy/outdoor/README.md) 操作；本文中的旧启动命令和文件路径仅供历史参考。

面向对象：拿到一台**已配置好的** Jetson AGX Orin 设备的人，快速上手使用 Robonix 对山猫进行**建图**和**导航**。

**Orin 设备信息：**

- 用户名：`nvidia`
- 密码：`<请向设备方确认>`
- 系统：Ubuntu 22.04 / JetPack 6.2（L4T R36.4）
- 已安装：ROS 2 Humble（默认 Fast DDS）、Robonix（`rbnx 0.1.x`）、`drdds` 预编译包（`/home/nvidia/drdds_build_ws`）、`rslidar_ws`（`/home/nvidia/rslidar_ws`）
- 部署包位于 `/home/nvidia/robot-deep_robotics-lynx_s10`

**与 Lite3 的关键区别（务必先读）：**

| 项目         | Lite3                                | 山猫 Lynx S10                                                              |
| ------------ | ------------------------------------ | -------------------------------------------------------------------------- |
| 底盘通信     | 运动主机 UDP → Zenoh ROS2 桥         | 机载电脑原生 ROS 2 `drdds` 话题（Fast DDS）                                |
| 中间件       | `rmw_zenoh_cpp`（需启动 zenoh 路由） | **默认 Fast DDS，不要设 `RMW_IMPLEMENTATION`**                             |
| 运动主机配置 | 需 SSH 进运动主机改 `network.toml`   | **无需**，机器人上电即原生发布话题                                         |
| 雷达         | MID-360（水平 360°）                 | RoboSense Airy ×2：前 `airy_201`（竖装竖直盘）、后 `airy_202`（水平 360°） |
| 相机         | Orbbec Gemini 330（USB，含深度）     | 机载 MediaMTX RTSP 广角 RGB（**无深度**）                                  |
| 机器人 IP    | `192.168.1.120`                      | `10.21.33.103`                                                             |

相关仓库：

- Robonix 本体：https://github.com/syswonder/robonix
- 山猫部署包：https://github.com/syswonder/robot-deep_robotics-lynx_s10
- 用户客户端：https://github.com/syswonder/robonix-client

______________________________________________________________________

## 0. 总览

山猫部署包是一个「最小 Robonix 部署」，包含底盘、传感（雷达 / IMU / 相机）、建图、导航所需的能力。三条脚本是全部入口：

| 脚本         | 作用                                 | 底层命令                                               |
| ------------ | ------------------------------------ | ------------------------------------------------------ |
| `./build.sh` | 拉取并构建 manifest 里的所有包       | `rbnx build -f robonix_manifest.yaml`                  |
| `./start.sh` | 启动整套部署（会先跑一次 stop 清理） | `rbnx boot --no-update-check -f robonix_manifest.yaml` |
| `./stop.sh`  | 干净停止，回收本部署残留进程         | `rbnx shutdown -f robonix_manifest.yaml`               |

启动后按顺序拉起：Atlas → Executor → Soma → Primitive（底盘 / IMU / 雷达 / 相机）→ Pilot → Liaison → Service（mapping / nav2）。

______________________________________________________________________

## 1. 登录 Orin 设备

使用以下凭据通过 SSH 登录到 Orin 设备：

```bash
ssh nvidia@<orin-ip-address>
# 密码：<向设备方确认>
```

或者直接在 Orin 设备上登录（用户名 `nvidia`）。

______________________________________________________________________

## 2. 部署包位置

部署包已安装在：

```bash
cd /home/nvidia/robot-deep_robotics-lynx_s10
```

Robonix、`drdds` 预编译包、`rslidar_ws` 均已安装完成，可直接使用。

______________________________________________________________________

## 3. 配置你的山猫

**重要：** 山猫与 Lite3 不同——它自带机载电脑，已原生发布 `drdds/msg/*` 与标准 `sensor_msgs/*` 话题，**不需要**再 SSH 进运动主机改配置文件。你需要确认的是网络连通、机器人已上电运行、以及 manifest 里的 IP 与你的机器人一致。

### 3.1 网络拓扑

- Orin 的 `eno1` 网口直连山猫，网段 `10.21.33.0/24`
- Orin 侧 IP：`10.21.33.200`（已配置）
- 山猫 IP：`10.21.33.103`
- Orin 的 WiFi（`wlP1p1s0`）用于上外网（VLM、ASR/TTS 等云服务）

### 3.2 检查网络连通

```bash
# 检查山猫连通性
ping -c1 10.21.33.103

# 检查路由（应走 eno1）
ip route get 10.21.33.103
```

### 3.3 确认山猫机载软件已运行

山猫需要**上电**，且机载软件（雷达驱动、MediaMTX 相机、`drdds` 话题发布）正在运行。先看山猫原生话题是否可见（用默认 Fast DDS，不设 `RMW_IMPLEMENTATION`）：

> 注意：`drdds/msg/*` 消息类型不在 `/opt/ros/humble`，而预编译在 `/home/nvidia/drdds_build_ws/install`。**必须额外 source 那个工作区**，否则 `ros2 topic` 会报 `The message type 'drdds/msg/...' is invalid`。

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/drdds_build_ws/install/setup.bash   # 必需：识别 drdds/msg/* 类型
export ROS_DOMAIN_ID=0

# 底盘运动状态（drdds，约 20 Hz）
ros2 topic hz /MOTION_INFO

# 融合 IMU（标准 Imu，约 200 Hz）
ros2 topic hz /IMU

# 山猫 LIO 融合位姿（仅机载 LIO 定位栈运行时才有数据）
ros2 topic hz /ODOM

# 相机 RTSP 是否可达（可选，curl 探测）
curl -s -o /dev/null -w '%{http_code}\n' rtsp://10.21.33.103:8554/video4 2>/dev/null || echo "RTSP 不可达（或无 curl 支持）"
```

> 说明：
>
> - 若 `/MOTION_INFO`、`/IMU` 都无数据，说明山猫未上电或机载软件未运行，先检查机器人侧。
> - `/ODOM`、`/LIO_ODOM` 只有山猫机载 LIO 定位栈运行时才发布；机器人单纯上电、LIO 未启动时这两个话题为空，属正常。
> - `/airy_201/points`（前雷达点云）不是山猫直接发布，而是由本机的 `rslidar_sdk`（`lynx_lidar` 原语拉起）发布，所以要等**部署启动后**才会出现。

### 3.4 核对 manifest 参数（可选）

如果你的山猫 IP 与默认值不同，需要修改：

```bash
cd /home/nvidia/robot-deep_robotics-lynx_s10
vim robonix_manifest.yaml
```

主要检查点：

- **底盘**（`lynx_quadruped`）：

  ```yaml
  usage_mode_ip: 10.21.33.103    # 山猫 IP（使用模式切换走本体监控协议）
  usage_mode_port: 30004         # 当前设备已实测支持明文 UDP 切模式，见 8.5
  usage_mode_strict: false       # 使用模式无法确认时仍下发 /NAV_CMD（仅告警）
  odom_source_topic: /fastlio/odom   # NX 上 FAST-LIO 的 odom->base_link
  ```

- **DDS 域**（见 3.5；一般不需要改）：

  ```yaml
  ROS_DOMAIN_ID: "42"            # 本部署私有域
  LYNX_ROBOT_DOMAIN_ID: "0"      # 山猫机载原生话题所在的域
  ```

- **雷达**（`lynx_lidar`）：

  ```yaml
  points_topic: /airy_201/points  # 前雷达（竖装竖直盘）
  ```

- **相机**（`lynx_camera`）：

  ```yaml
  channels:
    - {name: video4, url: "rtsp://10.21.33.103:8554/video4", enabled: true, primary: true}
  ```

### 3.5 DDS 域划分（建图必需）

本部署**不直接跑在域 0 上**，而是跑在私有域 `ROS_DOMAIN_ID=42`。原因是山猫机载电脑在域 0 上还发布了一棵自己的 TF 树：

- `map -> base_link`、`base_link -> base_gravity`，用的是**山猫自己的时钟**（实测比 Orin 快几十秒，且漂移）；
- 同一域里还会混入实验室其他机器（Wi-Fi 网段）发布的 `map` / `odom` / `base_link` TF。

tf2 对同一个 child frame 只有一份缓存。这些“未来时间戳”的 `base_link` 会让 tf2 把本机发布的 `odom -> base_link` 当成 `TF_OLD_DATA` 丢弃，并从缓存里清掉；RTAB-Map 查 `odom -> base_link` 时就会报：

```
Lookup would require extrapolation into the past. Requested time ... but the
earliest data is at time ... (future), when looking up transform from frame
[base_link] to frame [odom]
```

结果就是**点云预览正常、但 rtabmap 一帧都进不了图（Node 表为空，/map 不生成）**。

因此 `lynx_quadruped` 的 `start.sh` 会拉起 `scripts/chassis_domain_bridge.py`：一个进程同时挂载域 0（山猫）和域 42（本部署）两个 rclpy context，只转发底盘需要的 5 个话题：

| 话题                                 | 方向                     |
| ------------------------------------ | ------------------------ |
| `/MOTION_INFO`、`/BATTERY_DATA`      | 山猫 → 部署（域 0 → 42） |
| `/MOTION_STATE`、`/NAV_CMD`、`/GAIT` | 部署 → 山猫（域 42 → 0） |

其余全部留在私有域：Airy 驱动走自己的 UDP 组播，FAST-LIO、rtabmap、nav2 只看到我们自己的 TF 树。

> 手动排查**部署内部话题**（`/airy_201/points`、`/fastlio/odom`、`/odom`、`/map`）时： `export ROS_DOMAIN_ID=42`。 排查**山猫原生话题**（`/MOTION_INFO`、`/IMU`、`/ODOM`）时：`export ROS_DOMAIN_ID=0`。

______________________________________________________________________

## 4. 启动系统

配置确认无误后，启动 Robonix：

```bash
cd /home/nvidia/robot-deep_robotics-lynx_s10
./start.sh
```

`start.sh` 会自动：

- 清理残留进程
- source `/opt/ros/humble/setup.bash` 与 `.env`
- 启动 Atlas / Executor / Soma / Pilot / Liaison
- 拉起底盘、IMU、雷达、相机四个 Primitive
- 拉起 mapping、nav2 两个 Service

> ⚠️ **不要**在环境里 `export RMW_IMPLEMENTATION=rmw_zenoh_cpp`。山猫原生话题跑在默认 Fast DDS 上，改用 Zenoh 会让这些话题对本机不可见。`.env` 里那几行 `RMW_IMPLEMENTATION` 注释是故意保留关闭的。

### 4.1 验证系统健康

在另一个终端中检查：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/drdds_build_ws/install/setup.bash   # 必需：识别 drdds/msg/* 类型
export ROS_DOMAIN_ID=42   # 本部署私有域；山猫原生话题仍在域 0（见 3.5）

# 检查能力注册
rbnx caps

# 检查前雷达点云（应约 10 Hz）
ros2 topic hz /airy_201/points

# 检查重打标 IMU（源：前雷达内置 IMU /airy_201/imu）
ros2 topic hz /IMU/framed

# 检查 FAST-LIO 里程计（odom -> base_link）及转发后的底盘 odom
ros2 topic hz /fastlio/odom
ros2 topic hz /odom

# 检查建图输出的 TF 链（应能同时查到 map->odom 和 odom->base_link）
ros2 run tf2_ros tf2_echo map base_link

# 检查相机 RGB（仅当启用 lynx_camera 时）
ros2 topic hz /camera/video4/rgb/image_raw

# 检查 URDF 发布
ros2 topic echo /robot_description --once
```

> 雷达话题在雷达上电并回传 UDP 数据前不会有点云；`lynx_lidar` 会保持 `Deferred` 直到点云真正流动，属正常现象。

### 4.2 停止系统

```bash
cd /home/nvidia/robot-deep_robotics-lynx_s10
./stop.sh
```

______________________________________________________________________

## 5. 建图

如果你需要为自己的环境创建新地图，按以下步骤操作。

> ⚠️ **山猫建图的关键前提：** 前雷达 `airy_201` 是**竖装**的（扫描面为竖直圆盘，而不是水平 360°），其静态 TF 外参必须是 `roll 180° / pitch -90°`（绕前进轴翻面，让视野朝上扫墙）。若外参写错（例如 pitch 只取反但漏了 roll），会出现「地面全黑、墙面检测不到」的现象。排查细节见 `docs/建图排查-地面标黑-墙面缺失.md`。

### 5.1 修改 manifest

```bash
cd /home/nvidia/robot-deep_robotics-lynx_s10
vim robonix_manifest.yaml
```

找到 `service: mapping` 段，修改：

```yaml
service:
  - name: mapping
    config:
      algo: rtabmap
      map_id: my_map              # 你的地图名称
      map_mode: mapping           # 从 localization 改为 mapping
```

重启系统：

```bash
./stop.sh && ./start.sh
```

> 说明：山猫建图走「Option A」——mapping 不接外部里程计，由 RTAB-Map 自己对前雷达点云做 ICP 里程计（`odom -> base_link`），并发布 `map -> odom` 校正。因此建图时只需前雷达 + IMU 有数据即可。

### 5.2 打开建图 Web UI

建图 Web UI 默认只监听本机 `127.0.0.1`，所以**从远程电脑访问推荐用 SSH 隧道**：

```bash
ssh -L 8091:127.0.0.1:8091 nvidia@<orin-ip>
# 然后浏览器打开 http://127.0.0.1:8091
```

如果要在同网段直接用 IP 访问，先在 `.env` 里加一行：

```dotenv
MAPPING_WEBUI_HOST=0.0.0.0
```

然后 `./stop.sh && ./start.sh` 重启，再打开 `http://<orin-ip>:8091`（替换为 Orin 实际 IP）。

> ⚠️ 该页面**无鉴权**，绑到 `0.0.0.0` 意味着同网段任何人都能打开、切模式、删地图；只在可信网络这样做，个人使用请优先走隧道。

### 5.3 遥控走图

使用云深处官方遥控手柄或 App 慢速遥控机器狗：

**要点：**

- 速度慢（建议 0.10–0.15 m/s）
- 转弯平缓
- 覆盖所有要导航的区域
- 尽量走出回环（回到走过的地方）
- 观察 Web UI 实时地图，栅格应连续无错层

> 山猫前雷达是竖直盘、前向覆盖有限，走图时注意**尽量让墙面进入雷达视野**（贴近目标区域、慢速通过），必要时多绕几圈补全墙面。

### 5.4 保存地图

覆盖完成后：

1. 在 Web UI 点击 **Save**
2. 输入 map_id（如 `my_map`）
3. 地图保存在 `/home/nvidia/.robonix/maps/my_map/`

确认保存成功：

```bash
ls -la /home/nvidia/.robonix/maps/my_map/
cat /home/nvidia/.robonix/maps/my_map/meta.yaml
```

### 5.5 切回定位模式

编辑 manifest，改回：

```yaml
      map_id: my_map
      map_mode: localization      # 改回 localization
```

重启：

```bash
./stop.sh && ./start.sh
```

### 5.6 场景 Web UI（50107，可选）

除建图页外还有一个 Scene 场景页，默认监听所有网卡，可直接用 `http://<orin-ip>:50107` 访问，显示俯视地图、目标物体和机器人位姿。它同样无鉴权，只在可信网络使用。

`http://<orin-ip>:50107/user` 下能看到地图选择和房间标注，保存刷新后便能通过 `rbnx chat` 要求机器狗导航到目标区域。

______________________________________________________________________

## 6. 导航

导航功能在定位模式（`localization`）下使用已保存的地图。

### 6.1 验证导航就绪

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/drdds_build_ws/install/setup.bash   # 必需：识别 drdds/msg/* 类型

# 检查 map->odom 变换
ros2 run tf2_ros tf2_echo map odom

# 检查定位位姿
ros2 topic echo /robonix/map/pose --once

# 检查地图发布
ros2 topic echo /map --once

# 检查 2D scan（nav2 由前雷达点云投影生成）
ros2 topic hz /scanner/scan

# 检查导航动作服务器
ros2 action list | grep navigate_to_pose
```

### 6.2 初始位姿校准（如需要）

如果机器人初始位姿偏差较大，在建图 Web UI（见 5.2）中：

- 点击地图上机器人的真实位置
- 系统会播种位姿估计，用于重定位
- 等待几秒让系统重定位

### 6.3 发送导航目标

**方法1：命令行直接发 goal**

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.5, z: 0.0}, \
    orientation: {z: 0.0, w: 1.0}}}}"
```

**方法2：一句话交给 Robonix agent**

```bash
rbnx ask "导航到 x=3.0, y=2.0 的位置"
```

**方法3：开启会话 Robonix agent**

```bash
# 通过 robonix
rbnx chat
# 或是通过用户客户端：https://github.com/syswonder/robonix-client
# 本地下载用户客户端后按 readme 配置后即在 http://127.0.0.1:7860 打开 agent 界面
```

**方法4：查看可调用的工具**

```bash
rbnx tools
```

取消导航、查询状态等能力也都在 `rbnx tools` 列出的工具里，按工具名调用即可。

### 6.4 odom 健康保护（start.sh 自动启动）

导航的最终速度不再直接进 `/cmd_vel`：`./start.sh` 会拉起 `scripts/odom_guard.py`， 链路是

```
nav2 velocity guard --/cmd_vel_service--> odom_guard --/cmd_vel--> lynx_quadruped
```

- `/odom` 正常时原样转发导航速度；
- `/odom` 停更超过 0.5 s、出现 NaN/inf、或单步跳变（>0.5 m / >1.5 rad）时， 持续发零速，并向 `/navigate_to_pose/_action/cancel_goal` 发"取消全部目标"； FAST-LIO 崩塌时 `lynx_fastlio` 会抑制 `/fastlio/odom`，这里表现为停更；
- odom 连续 2 s 正常后放行，但**导航目标已经取消，需要重新下发**。

日志：`logs/odom_guard.log`；阈值在 `config/odom_guard.yaml`。 注意：pilot 直接调 `chassis/move`（走 `/NAV_CMD`）不经过这条闸门。

______________________________________________________________________

## 7. 快速参考

### 7.1 常用命令

```bash
# 启动系统
cd /home/nvidia/robot-deep_robotics-lynx_s10 && ./start.sh

# 停止系统
cd /home/nvidia/robot-deep_robotics-lynx_s10 && ./stop.sh

# 查看能力列表
rbnx caps
```

### 7.2 重要文件路径

| 路径                                         | 说明               |
| -------------------------------------------- | ------------------ |
| `/home/nvidia/robot-deep_robotics-lynx_s10/` | 部署包根目录       |
| `/home/nvidia/.robonix/maps/`                | 保存的地图         |
| `/home/nvidia/.robonix/scene/annotations/`   | 语义标注           |
| `/home/nvidia/drdds_build_ws/`               | drdds 预编译消息包 |
| `/home/nvidia/rslidar_ws/`                   | 雷达驱动工作区     |
| `/opt/ros/humble/setup.bash`                 | ROS 2 环境         |

### 7.3 关键网络地址

| 项目         | 地址                                                                                                                                          |
| ------------ | --------------------------------------------------------------------------------------------------------------------------------------------- |
| Orin 网口 IP | `10.21.33.200`（已配置）                                                                                                                      |
| 山猫 IP      | `10.21.33.103`                                                                                                                                |
| 使用模式切换 | `10.21.33.103`：`30003` = TLS1.3 + mTLS（需客户端证书，否则回 `certificate required`）；`30004`：2026-11-12 已实测可用明文 UDP 帧切换，见 8.5 |
| 相机 RTSP    | `rtsp://10.21.33.103:8554/video{0,2,4,6}`                                                                                                     |
| 建图 Web UI  | `http://127.0.0.1:8091`（SSH 隧道，见 5.2）                                                                                                   |
| Scene Web UI | `http://<orin-ip>:50107`                                                                                                                      |

### 7.4 关键 ROS 话题

| 话题                                    | 域  | 说明                                          |
| --------------------------------------- | --- | --------------------------------------------- |
| `/MOTION_INFO`                          | 0   | 山猫底盘运动状态（drdds，桥接到 42）          |
| `/MOTION_STATE` `/NAV_CMD` `/GAIT`      | 0   | 底盘控制（域 42 发布，桥接到 0）              |
| `/airy_201/points`                      | 42  | 前雷达点云（竖装，建图/导航主源）             |
| `/airy_201/imu` → `/IMU/framed`         | 42  | 前雷达内置 IMU（原语补 frame_id 后重打标）    |
| `/Odometry` → `/fastlio/odom` → `/odom` | 42  | FAST-LIO 位姿；lynx_quadruped 转发为底盘 odom |
| `/map`                                  | 42  | rtabmap 2D 占用栅格                           |
| `/scanner/scan`                         | 42  | nav2 由点云投影的 2D 激光扫描                 |
| `/camera/video4/rgb/image_raw`          | 42  | 相机 RGB（RTSP，仅 RGB 无深度）               |

______________________________________________________________________

## 8. 故障排查

### 8.0 ROS 环境：`invalid message type` / `ros2 topic` 卡住

**报错 `The message type 'drdds/msg/...' is invalid`：**

`drdds/msg/*` 消息类型不在 `/opt/ros/humble`，需要额外 source 预编译工作区：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/drdds_build_ws/install/setup.bash   # 缺了这一行就会报 invalid
```

（各原语的 `scripts/start.sh` 内部都会 source 这一行，所以部署正常跑时不影响；只有你**手动**用 `ros2 topic` 排查时才需要自己加。）

**`ros2 topic list` / `ros2 daemon` 卡住：**

通常是残留的 ros2 daemon 卡死（例如之前挂起的 `ros2 topic echo`）。先按 PID 清理再重试：

```bash
# 找到卡住的进程
ps -ef | grep -E 'ros2 topic|_ros2_daemon' | grep -v grep

# 按上面查到的 PID 逐个杀掉（勿用 pkill -f 模糊匹配，可能误杀自己的 shell）
kill -9 <pid>

# 重新执行 topic 命令
ros2 topic list
```

### 8.1 底盘里程计 / 运动状态无数据

检查：

- 山猫是否上电、机载软件是否运行：`ping -c1 10.21.33.103`
- 原生话题是否可见：`ros2 topic hz /MOTION_INFO`、`ros2 topic hz /ODOM`
- 是否误设了 `RMW_IMPLEMENTATION=rmw_zenoh_cpp`（山猫必须用默认 Fast DDS）

> 注意：`/odom` 转发自山猫 `/ODOM`（LIO 融合位姿），**只有在机器人完成定位后才有意义**。两种“异常”都属正常：山猫机载 LIO 定位栈没跑时 `/ODOM` 完全没有数据；LIO 在跑但尚未定位时，读数会是乱值（巨大的 x/y/z）。

### 8.2 雷达无数据 / 建图墙面缺失

检查：

- 雷达是否上电：`ros2 topic hz /airy_201/points`
- 前置雷达静态 TF 外参是否正确（应 `roll 180° / pitch -90°`），见 `docs/建图排查-地面标黑-墙面缺失.md`
- `urdf/S10.urdf` 的 `front_lidar_joint` 与 `primitive-lynx_lidar/scripts/start.sh` 里的静态 TF 是否一致

### 8.3 相机无画面

检查：

- 只提供 **RGB**（无深度），`/DEPTH_IMAGE` 数据不流动是已知现象
- RTSP 可达性：`curl -s -o /dev/null -w '%{http_code}\n' rtsp://10.21.33.103:8554/video4`
- manifest 里 `lynx_camera` 的通道 `enabled: true` 是否正确、是否只保留一路主通道

### 8.4 导航无反应

检查：

- 是否在 `localization` 模式
- 地图是否已加载：`ros2 topic echo /map --once`
- map->odom 变换是否存在：`ros2 run tf2_ros tf2_echo map odom`
- 初始位姿是否正确（在建图 Web UI 中校准）
- 导航速度上限（当前 0.35 m/s，见 nav2 参数），确认不是被速度保护拦下

### 8.5 底盘不动作（`move` / 直接移动）

检查：

- 机器人是否处于**导航模式**（RL 控制 17 + 敏捷步态 0x3002 + 使用模式 = 导航(1)）。这三者是 `/NAV_CMD` 生效的前提
- 正常流程：先 `posture("stand")` 或 `posture("rl")`，用 `get_posture` 确认 `rl_control`，再 `move`
- **2026-11-12 实测修正**：`10.21.33.103:30004` 可接收明文 UDP 协议帧，已成功切换并读回确认。此前“无证书不能切换”的结论不适用于当前设备。
- 依据 `S10软件开发指南202607.md` 的 1.2.2、1.2.4：使用模式为 Type=`0x00100002`、Command=`0x00500002`、Items=`{"Mode":1}`；平地导航步态为 Type=`0x00100001`、Command=`0x00300002`、Items=`{"GaitParam":12290,"ActionParam":0}`。完整帧格式见下面脚本。
- 只有读取 BasicStatus 确认 `ControlUsageMode=1`、`MotionState=17`、`Gait=12290` 后才算切换成功；不能只凭已发送判断。
- 室外底盘原语本身不自动切模式。用户已授权准备导航、机器狗已站稳且没有正在执行的任务时，执行人员应主动调用下面的 `--apply` 指令并确认反馈，不要每次要求用户手动切模式。

```bash
# 只读状态
python3 tools/navigation/prepare_navigation.py
# 切导航模式和平地导航步态，不发送速度；要求当前已处于 RL 站立状态17
python3 tools/navigation/prepare_navigation.py --apply
```

### 8.6 建图 Web UI 有点云，但不生成地图

**现象**：Web UI 里能看到实时点云，但 `/map` 一直为空、rtabmap 数据库 `Node` 表为 0。注意 Web UI 的实时点云只是 `/airy_201/points` 的预览，**不代表 rtabmap 收到了可用位姿**。

根因是 rtabmap 查不到扫描时刻的 `odom -> base_link`。按顺序排查：

```bash
export ROS_DOMAIN_ID=42   # 本部署私有域

# 1) 位姿是否严重滞后？比较 Odometry 的 stamp 与本机时间
ros2 topic echo /Odometry --once --field header.stamp
date +%s.%N

# 2) TF 链是否可用（应能查到，且时间戳与点云接近）
ros2 run tf2_ros tf2_echo odom base_link

# 3) 地图是否真的为空
ros2 topic echo /map --once --field info
```

- **`/Odometry` 时间戳落后几秒**：FAST-LIO 启动时（IMU 初始化）积压的扫描队列没有排空，`odom -> base_link` 永远比实时点云晚 ~5 s，超过 rtabmap 的 `wait_for_transform: 1.5`。确认已运行打过补丁的 FAST-LIO：

  ```bash
  cd primitives/primitive-lynx_fastlio && ./scripts/setup_fastlio.sh
  ```

  补丁把扫描队列限制为 3 帧（`patches/lidar-queue-bound.patch`），TF 延迟降到几百毫秒。

- **mapping 日志出现 `TF_OLD_DATA` / `Lookup would require extrapolation ... earliest data is at <未来时间>`**：说明有别的进程在同域写 `base_link` TF 且时钟不对。确认部署跑在私有域：`echo $ROS_DOMAIN_ID` 应为 `42`（见 3.5），不要在域 0 上启动本栈。

______________________________________________________________________

## 9. 更多帮助

- Robonix 官方文档：https://github.com/syswonder/robonix
- 山猫部署包：https://github.com/syswonder/robot-deep_robotics-lynx_s10
- 用户客户端：https://github.com/syswonder/robonix-client

如遇到问题，请查看部署包中的 `docs/` 目录（如 `建图排查-地面标黑-墙面缺失.md`）、各 `primitives/*/README.md` 与 `CAPABILITY.md`，或联系技术支持。
