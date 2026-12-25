# BeingBeyond D1 EDU 机器人

_[English](./README.md)_

`robonix.robot.beingbeyond.d1_edu` — BeingBeyond D1 EDU 桌面机器人的 Robonix 整机部署： 固定底座 2 自由度头部 + 6 自由度机械臂（共用一条串口链路）+ 六轴灵巧手 + 左眼 USB 双目相机。

核心是**方块抓取技能**（`cube_grasp`，6 个 MCP 工具），由 `rbnx chat` 经 Pilot 触发。 **无 ROS 2**——所有原语直连厂商 SDK 并以 gRPC 提供能力。

<img src="./assets/robot.jpg" alt="BeingBeyond D1 EDU 桌面机器人" width="560">

## 能力

| MCP 工具                   | 作用                                                         |
| -------------------------- | ------------------------------------------------------------ |
| `grasp_cube`               | 单次调用完成检测 → 抓取 → 放回原位 → 退回。**chat 默认入口** |
| `pick_cube` / `place_cube` | 抓起并保持 / 放回并退回                                      |
| `detect`                   | 只读：返回桌面方块的基座系坐标与朝向                         |
| `verify`                   | 复核某位置有无方块                                           |
| `show_cubes`               | 头部转到标定视角，机器人桌面弹出实时画面                     |

设备调用总开关为环境变量 `D1_GRASP_LIVE=1`（默认关闭）；自动动作不需要终端，分阶段流程需要交互终端。调用语义、参数与失败数据见技能包的 [`CAPABILITY.md`](./skills/cube_grasp/CAPABILITY.md)。

## 平台与硬件盘点

**计算平台**：Jetson（aarch64），native（非容器）。**无 ROS 2**——原语直连 EDU SDK/DexHand SDK，以 gRPC 提供能力。Python 3.10；每个包在构建时用 `uv` 创建自己的环境（见下文"环境搭建"）。构建验证所用 Robonix 版本：`rbnx 1.1.0`（commit `e66e4abe…`，2026-11-28 构建）。

**硬件与连接**：

| 设备                       | 连接                                                                                    |
| -------------------------- | --------------------------------------------------------------------------------------- |
| 头部 + 机械臂（2 + 6 DOF） | 串口 `/dev/ttyUSB0` @ 1000000（**头与臂共用这一个口**，优先 `/dev/serial/by-id/...`）   |
| 灵巧手                     | PCAN-USB（0c72:000c）`can1` @ 1000000（`start.sh` 只读识别；DOWN 时由手原语 init 拉起） |
| 相机                       | USB 双目（SunplusIT SPCA2100），取左眼 640×480@30                                       |

**坐标系**：整机只维护一棵 URDF（`urdf/robot_right_hand.urdf`，与 EDU SDK 默认模型逐字节一致），根 link 为 `link0`，头链、臂链、手与相机 frame 均在其内。固定底座、无 ROS 2，故没有 TF 发布方——像素→base 的变换由技能内手眼标定单应完成，标定文件是这条链路的唯一真值来源。

**安全边界**：

- **无软件急停**。只能靠硬件断电 / 物理急停。首次运动前必须验证硬件急停可独立停住臂与手。
- arm 的 `move_pose` 仅在 IK 收敛且位置误差 ≤ `ik_pos_tol`（默认 0.01 m）、姿态误差 ≤ `ik_rot_tol` 时下发，否则报错不动作；命令成功 ≠ 到位，闭手/接触 ≠ 抓牢。
- 总线权限：串口需 `dialout` 组或 udev 规则；手 CAN 的免密 sudo 规则见手原语 README。
- 看门狗：任何提供方在输入超时、进程退出或 `CMD_SHUTDOWN` 时停止硬件输出。
- 无碰撞规划与桌面接触检测；技能不做碰撞检查，运动期间须有人到场。

## 部署构成

| 类型      | 实例名       | 包                                                 | 路径                                                  |
| --------- | ------------ | -------------------------------------------------- | ----------------------------------------------------- |
| primitive | `d1_arm`     | `robonix.primitive.beingbeyond.d1_edu.arm`         | `./primitives/head_arm`                               |
| primitive | `d1_hand`    | `robonix.primitive.beingbeyond.d1_edu.hand`        | `./primitives/hand`                                   |
| primitive | `d1_camera`  | `robonix.primitive.v4l2`（通用 V4L2 相机）         | `${ROBONIX_SOURCE_PATH}/primitives/camera/v4l2`       |
| skill     | `cube_grasp` | `robonix.skill.beingbeyond.d1_edu.cube_grasp-rbnx` | `url` + `branch`（独立仓库，取到 `rbnx-boot/cache/`） |

本目录只做**组装与本体专属配置**：清单、soma/urdf、离线标定工具。每个包的能力表、配置字段（`config.spec`）与安全说明见各包自己的 README。

## 结构

```text
robots/beingbeyond-d1-edu/
├── robonix_manifest.yaml   # 部署清单：系统组件 + 3 原语 + 1 技能
├── soma.yaml               # D1 EDU body model（urdf.path → ./urdf/）
├── .env.example            # 设备路径 + VLM 端点模板（copy 为 .env）
├── assets/robot.jpg        # catalog 预览图
├── build.sh / start.sh / stop.sh   # 便捷入口
├── urdf/
│   ├── robot_right_hand.urdf   # 整机 URDF（供 soma / IK 用），根 link = link0
│   ├── scripts/fetch-assets.sh  # 从 Robonix Hub 下载下面的网格
│   └── meshes/                 # URDF 引用的 STL（不入库，构建时下载）
├── tools/
│   └── arm_calibration/    # 手眼标定工具链（采点/拟合/验证；可运动，须现场授权）
└── primitives/
    ├── head_arm/           # 头臂原语
    └── hand/               # 灵巧手原语
```

## 资产

大的二进制文件托管在 Robonix Hub，构建时下载并做 SHA-256 校验：

| 资产                           | 分类         | 版本 | 内容                                                                                                                                                        |
| ------------------------------ | ------------ | ---- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `beingbeyond-d1-edu-meshes`    | `robot_mesh` | v1   | `urdf/robot_right_hand.urdf` 引用的 33 个 STL 网格，原样取自 BeingBeyond D1 EDU SDK 0.2.0 的 wheel；由 `urdf/scripts/fetch-assets.sh` 下载到 `urdf/meshes/` |
| `beingbeyond-d1-edu-cube-yolo` | `ai_weights` | v1   | YOLO OBB 方块检测权重 `best.pt`（约 113 MB）；由技能的 `scripts/fetch_assets.sh` 下载                                                                       |

解析、TF 和控制只需要 URDF 文本；网格只在可视化和仿真中渲染，所以网格下载失败只是警告，不会让构建失败。

## 环境搭建（全新 Jetson，从零开始）

系统要求：Ubuntu 22.04（Jetson），aarch64，Python 3.10，`uv` 在 `PATH` 上（[安装方法](https://docs.astral.sh/uv/getting-started/installation/)），以及 `rbnx`（在 `PATH` 上或经 `RBNX_BIN` 指定）并已注册本源码树（`rbnx setup`）。首次安装系统包（含 sudo）：

```bash
sudo apt-get update
sudo apt-get install curl unzip libgl1 libglib2.0-0 v4l-utils usbutils
```

之后直接运行 `bash build.sh`。它会下载网格并执行 `rbnx build -f robonix_manifest.yaml`，每个包各自构建自己的环境：

- `primitives/head_arm` 和 `primitives/hand` 各自创建 `rbnx-build/venv`，从 [BeingBeyond/Beingbeyond_D1_edu_nx](https://github.com/BeingBeyond/Beingbeyond_D1_edu_nx) 下载 BeingBeyond D1 EDU SDK wheel 及其锁文件（固定到提交 `e6e75b6`，做 SHA-256 校验）并安装。
- `cube_grasp` 不在这个目录里：`rbnx` 会把它从 [skill-cube_grasp-rbnx](https://github.com/syswonder/skill-cube_grasp-rbnx) 取到 `rbnx-boot/cache/`，在那里执行它自己的 `build.sh`；它的 Python 和 YOLO 环境按该仓库 README 的说明准备。
- 通用相机原语安装它自己的 `requirements.txt`。

SDK 只提供 cp310 aarch64 wheel，换到其他主机上，头臂、手和技能的构建会直接报错。下载直连 GitHub 和 Hub，认通用的 `HTTPS_PROXY` 环境变量；文件缓存在 `~/.cache/robonix/assets`，所以每个文件只下载一次，再分别装进各个包的环境。

## 构建与启动

前置：`rbnx` 在 PATH（或 `RBNX_BIN` 指定）、三个设备就绪且总线权限已配。

```bash
cp .env.example .env && $EDITOR .env    # 设备路径 + VLM_BASE_URL / VLM_API_KEY / VLM_MODEL
bash build.sh                           # 下载网格 + rbnx build -f（占位设备变量，不碰硬件）
bash start.sh                           # 读取 .env、校验设备 → rbnx boot（启动真实原语，激活可能运动）
```

另一终端验收：

```bash
rbnx caps -v                            # 3 原语为 ACTIVE；技能 INACTIVE（规范行为）
rbnx logs -d ./rbnx-boot/logs -l warn
rbnx chat                               # 例："抓一下红色方块"
bash stop.sh                            # 可能触发回 home 与张手，不能当急停
```

**首次上机不要从运动开始**：先复制清单为无运动副本（移除运动原语条目），只验证相机快照、`arm/get_state`、技能 `detect` 等只读能力；确认返回坐标合理后再逐个加回运动实例。抓取前提：桌面只有一个方块（当前模型只识别红方块）、手臂范围内无人无物；技能返回 `unknown` 时必须有人到场检查。

## 说明

- 技能的标定/对准/手型数据在技能包 `models/`（本机专属，指纹绑定）；YOLO OBB 权重和推理环境由技能的 `build.sh` 准备（见技能包 README）。
- 对准参数只在桌面中间一个位置校准过；目标偏离该位置越远，落点偏差越大，抓取前先用 `detect`/`verify` 复核。
- 头部相机重装或桌面高度变化后必须重新标定（`tools/arm_calibration/`）。
- arm 运动档位、速度等本体参数在清单 `config:` 中调整，依据见各包 `config.spec`。
- 下载依赖时报证书错误时，先检查系统时间（`date`）；时钟不对会把有效证书判成"尚未生效"。

## 许可证

MulanPSL-2.0
