# Go2 室内建图与多点导航

在 Robonix 主仓的 `robots/unitree-go2` 目录运行 `./go2 setup`。它会准备建图、导航和点云转换服务。先用 `./go2 demo` 走一遍室内示例，再接自己的机器狗。

| 现在想做什么                           | 从哪里开始                                                                                                                                        |
| -------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| 没有机器狗，先验收整套软件             | [首次安装与示例](#%E9%A6%96%E6%AC%A1%E5%AE%89%E8%A3%85%E4%B8%8E%E7%A4%BA%E4%BE%8B)                                                                |
| 直接说话或打字、在浏览器操作仿真       | [用 Client 说话或打字导航](#%E7%94%A8-client-%E8%AF%B4%E8%AF%9D%E6%88%96%E6%89%93%E5%AD%97%E5%AF%BC%E8%88%AA)                                     |
| 用手柄从零建图，回退、续建或只重扫一块 | [实机建图](#%E5%AE%9E%E6%9C%BA%E5%BB%BA%E5%9B%BE)                                                                                                 |
| 给自己的走廊取名、预览路线             | [记录目标与预览](#%E8%AE%B0%E5%BD%95%E7%9B%AE%E6%A0%87%E4%B8%8E%E9%A2%84%E8%A7%88)                                                                |
| 在现场监督下走多个目标点               | [执行与停车](#%E6%89%A7%E8%A1%8C%E4%B8%8E%E5%81%9C%E8%BD%A6)                                                                                      |
| 接任务系统，查版本或复现问题           | [服务与任务接口](#%E6%9C%8D%E5%8A%A1%E4%B8%8E%E4%BB%BB%E5%8A%A1%E6%8E%A5%E5%8F%A3) · [排查与证据](#%E6%8E%92%E6%9F%A5%E4%B8%8E%E8%AF%81%E6%8D%AE) |

## 首次安装与示例

使用普通用户和可写的本地目录。下列命令不连接实机。第一次构建需要访问 GitHub、Rust 和 Python 软件源。`setup` 不会用 sudo 改系统依赖、改网卡或启动底盘。

```bash
git clone -b dev https://github.com/syswonder/robonix.git
cd robonix
git submodule update --init capabilities/lib/{common_interfaces,rcl_interfaces,unique_identifier_msgs}
cd robots/unitree-go2
./go2 test
./go2 doctor
./go2 setup
./go2 demo
```

**验收方法**　示例在独立网络和 ROS 环境中生成房间、墙、隔断和柜子的合成传感器数据。实际运行点云转换、SLAM 建图、保存、重启定位、Nav2 规划和 Robonix 导航服务。顺序为入口 → 转角 → 房间。看到 `SIMULATION PASS` 后，打开终端里的 `file:///…/navigation/route.html`，点目标高亮路径，再点恢复全览。`navigation/events.jsonl` 保存每次请求和到达回执。预览长度是规划值，执行时会重算。底盘由进程内的仿真对象代替，整个示例不连接真机，不能据此验收实机。

### 主机准备

在 Ubuntu 22.04 x86_64、系统 Python 3.10、ROS 2 Humble 上验证。建议新开终端，避免叠加旧 ROS、Conda 和其他部署环境。请先安装 [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)、[Rust stable](https://rustup.rs/) 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)，确保 `cargo`、`rustc`、`uv` 都在 PATH。`./go2 test` 只依赖系统 Python 和 PyYAML，缺 NumPy 时会跳过相应数据测试。

已配置 ROS 软件源的 Ubuntu 主机可按需补齐以下依赖。`doctor` 会列出主要缺项，首次运行提示尚未构建属正常。

```bash
sudo apt install git build-essential cmake pkg-config libssl-dev protobuf-compiler \
  python3-colcon-common-extensions python3-yaml python3-numpy python3-pil \
  libceres-dev libeigen3-dev libsuitesparse-dev liblapack-dev libboost-serialization-dev \
  libboost-thread-dev libboost-filesystem-dev libboost-system-dev libtbb-dev qtbase5-dev \
  bubblewrap ros-humble-rmw-cyclonedds-cpp ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan ros-humble-imu-filter-madgwick \
  ros-humble-rtabmap-ros ros-humble-tf2-sensor-msgs ros-humble-robot-state-publisher
```

- 地图服务的位姿图工具要求系统中的 `slam_toolbox` **2.6.10**。原生构建还会检查 RTAB-Map 等包，本配置选择 `slam_toolbox` 建图、AMCL 定位。无需 Docker、显卡或大模型密钥。实机校时另用 `ip`、`tcpdump` 和桌面授权工具 `pkexec`。
- `setup` 使用主仓的建图、导航、机器人描述和音频桥。缺少 `services/mapping` 时，请先确认该依赖已经合入。仅对私有构建副本应用[适配补丁](patches/)。外部依赖版本见 [sources.json](sources.json) 和 [unitree.sh](../../scripts/unitree.sh)。可用 `UNITREE_SDK2_DIR` 和 `UNITREE_ROS2_DIR` 指定已有源码目录。
- 修改代码或更新提交后，先停掉当前部署再运行 `./go2 setup`。默认使用 `~/.local/share/robonix/go2-indoor`。多个克隆可各自设置 `GO2_INDOOR_HOME` 为独立的绝对路径，两个终端保持一致。请放在家目录下，避免在 `/tmp`、只读目录或含空格的路径中构建。
- 已有本地镜像时可用 `./go2 setup --sources /path/to/mirrors`，镜像按 `sources.json` 的相对目录名存放并包含指定提交。仍需 Unitree 源码和 Cargo、uv 依赖缓存。内存紧张可用 `CMAKE_BUILD_PARALLEL_LEVEL=2 ./go2 setup`。

### 复测地图功能

```bash
./go2 demo --full
```

完整示例比普通示例多运行几分钟。它使用相同的服务和网页接口，等自动检查点保存，再做一个较新的保存点，回退到先前的自动检查点。在入口重新定位后向拐角后方扩图，随后用多边形选择一块区域，在框外定位、进入选区重扫新增的柜子，最后在更新后的地图上跑同一条三点路线。原图、续建图和更新图分别保存为 `demo_room`、`demo_extended` 和 `demo_updated`。检查点编号、框内新扫描数及各点回执会打印在终端。仿真网络与宿主机隔离，运行时无需打开网页。

## 用 Client 说话或打字导航

**已经按原流程部署过**　先结束正在运行的室内部署，备份原地图、校时和 `mark` 点表。进入主仓的 `robots/unitree-go2`，确认 `GO2_INDOOR_HOME` 指向之前使用的数据目录，重新执行 `./go2 setup`。只用命令行时无需安装 Client。

### 先在浏览器里试

在原有主机依赖之外，准备 Python 3.11 或更高版本和 Ubuntu 的 `libportaudio2`。ROS 继续使用系统 Python 3.10。可用 `export GO2_CLIENT_PYTHON=/绝对路径/python3.11` 指定 Client 解释器。构建需要下载音频依赖与本地识别模型，运行时无需模型密钥。

```bash
./go2 doctor --client
./go2 setup --client
./go2 demo --interactive
```

从仅命令行的旧部署升级时，首次检查可能提示缺少 Client 组件。补齐主机依赖后执行 `./go2 setup --client`，再用 `./go2 doctor --client` 复查。此配置同时在本机启动 Vitals，向 Client 提供设备和模块状态。界面可见的内容取决于本体实际发布的数据。旧版已编译的 Client 不带 Vitals 时也能继续导航。

等终端打印 `SIM · CLIENT` 和 `SIM · MAP`，分别打开这两个本机地址。端口每次自动选择。在 **Client → 新对话** 输入「有哪些地点」，或点 **开始录音** 说话，F2 也可开始或结束录音。地图页显示仿真位姿和实时激光。按 Ctrl+C 结束示例。两个端口只服务本次仿真，示例不会读取现场地图或连接实机。录音使用运行 Client 的电脑的麦克风，桌面须有可用的默认输入设备。隔离环境下建议使用桌面 PulseAudio 或 PipeWire 音频服务。

| 想做什么         | 直接输入或说                   | 如何判断                                                               |
| ---------------- | ------------------------------ | ---------------------------------------------------------------------- |
| 先看路线         | 预览经过入口和转角，最后到房间 | 显示顺序与规划距离，不下发行走请求                                     |
| 只给终点         | 去房间                         | 从当前位姿自动规划到房间                                               |
| 每一站都要到     | 依次去入口、转角和房间         | 每站各有一次到达回执，随后自动规划下一站                               |
| 中途经过，终点停 | 经过入口和转角，最后到房间     | 一次下发整条路线，中间按途经点处理。也可以说「去房间，途经入口和转角」 |
| 看进度或结束     | 导航状态、取消导航             | 也可点同一会话的 **Stop / 停止**。停止录音只会结束收音并提交识别结果   |

**如何选**　要检查每个房门，就用「依次去」。只希望沿指定走廊走到最后一个房间，就用「经过」。连续途经使用 Nav2 的 `NavigateThroughPoses`。当前[行为树](../../config/navigate_through_poses.xml)在 0.7 米范围内移除已通过的中间点，不强制在中间点停车或对齐朝向。界面按实测定位显示「经过…附近」。转弯、避障、重新规划、定位变化都可能引起减速、停车或任务中止。单终点只约束终点，具体走哪条通道由规划器决定。

### 换成自己的 Go2

1. 参照下文完成[实机建图](#%E5%AE%9E%E6%9C%BA%E5%BB%BA%E5%9B%BE)和[记点](#%E8%AE%B0%E5%BD%95%E7%9B%AE%E6%A0%87%E4%B8%8E%E9%A2%84%E8%A7%88)。终端 A 加载自己的地图，例如 `./go2 navigation floor1 --client`。这时仅定位、预览。终端 B 用 `./go2 mark` 给自己的位置取名。已保存的同图地点可以直接复用。
2. 终端 B 运行 `./go2 client`，打开 [本机 Client](http://127.0.0.1:7860/)。Client 和室内部署都跑在当前工作站，Atlas 为 `127.0.0.1:50051`。需要时点连接，等待服务上线。不要另起第二套同端口部署。先发「有哪些地点」，再按实际名称预览一条路线，核对[定位网页](http://127.0.0.1:8091/)。
3. 现场要执行时，先结束仅预览的部署。按[执行与停车](#%E6%89%A7%E8%A1%8C%E4%B8%8E%E5%81%9C%E8%BD%A6)完成原有现场确认，**将其中启动命令换为 `./go2 navigation floor1 --client --supervised`**。打开或重新连接 Client。此时发送导航指令会请求机器狗行走，前面加「预览」仍然只规划。无需再在终端重复下发 `--execute`。先试一个近点，操作员全程随行并能立即接管、急停。
4. 运行中可查进度或取消，换路线先取消并确认停稳。Client 会话断开会请求取消它拥有的路线。不要用关窗口代替急停。命令行和 Client 共用地图、点表、执行锁、日志及控制权，在哪个入口发起就在哪个入口正常停止。

这是面向当前地图的导航对话模式。文本和语音识别的最终文字使用同一套地点匹配。识别会处理空格、大小写和中文数字等常见差异，地名不清或同名会给出提示，不会猜着走。建议用读音清楚的自然地名。该配置不依赖通用大模型或独立的 `semantic_navigation` 技能，不负责开放式问答、任意代码任务、认人或临时找物。语音输入用本地流式识别，进度和结果用文字返回。

### 自动验收

```bash
./go2 demo --client
./go2 demo --full --client
```

第一条自动跑 Client 的未知地点、预览、取消、单点、三站和连续返程。第二条还会在导航前做检查点回退、换位置续建、区域重扫。默认使用文字，不打开桌面麦克风。自动验收看 `SIMULATION PASS`，交互模式按实际操作查看每条任务结果。

带 `--client` 的自动验收会在终端打印输出目录。在该目录下查看 `navigation/client-events.jsonl` 中的对话记录和 `routes/*/events.jsonl` 中的每条路线。预览请求会生成 `routes/*/route.html`。`preview_complete` 表示规划完成，`route_complete` 表示路线执行完成。

可用 `GO2_DEMO_VOICE_DIR="$HOME/go2-audio" ./go2 demo --client` 复测录音。提供下表中的一个或多个文件，16 kHz、单声道、16 位 PCM WAV，留少量首尾静音。示例通过官方 Client 音频服务的 `/inject_mic` 仅向下一次收音提供 PCM 样本，后续经过音频桥、语音识别与实际导航服务。未提供对应文件的步骤使用文字。`Voice test` 和 `ASR` 行给出实际使用的文件和识别结果。

| 文件           | 录制内容                     |
| -------------- | ---------------------------- |
| `single.wav`   | 去目标点一                   |
| `stations.wav` | 依次去大厅、电梯和房间       |
| `through.wav`  | 经过电梯和入口，最后回到起点 |

若能发文字、语音无响应，在 Client 的 Audio 页面核对输入设备和 `audio_client_bridge`。确认 Python 3.11+、PortAudio 和识别模型齐全，检查是否有其他 Client 占用音频桥。`./go2 doctor --client` 可复查构建产物。仿真日志在终端输出的目录，`navigation/client-events.jsonl` 保存任务事件，`routes/` 保存每条路线的日志和预览。

## 实机建图

[实机安全说明](../../README.md#hardware) 适用于以下所有步骤。当前配置面向专网直连工作站、符合本仓库话题约定的 Go2、MID-360、雷达里程计和 SportModeState。先核实专网、传感器来源、安装位姿、坐标变换、控制权、手柄接管和急停。不同传感器、模式或固件要先做只读核对。启动不会让机器人起立或自动行走。

**终端 A**　进入仓库，选择已确认的 Go2 专用网卡。可用 `ip -br address` 查看网卡名称。只读检查需能收到机器人数据。

```bash
read -rp "Go2 专网网卡名 " GO2_NETWORK_INTERFACE
export GO2_NETWORK_INTERFACE
./go2 inspect
./go2 calibrate
```

`inspect` 读取约 8 秒，显示模式、原始状态标记、步态和样本数。`calibrate` 通过已有只读工具收集约 30 秒发布者身份和 75 秒时间样本，可能弹出系统抓包授权窗口。检查结果后按提示决定是否接受本次时间修正。它只修正私有数据副本，不修改系统时间、网络或运动许可。校时文件有效期一小时。更换机器人、重连后发布者变化或校时过期时重新执行。没有有效数据时先看终端指出的日志，避免使用别人的校时文件。

在终端 A 输入**本机只读核验过**的状态值。标记有多个时用英文逗号分开。手柄在站立和行走时可能出现不同的数值，未识别的标记需先核对固件与状态含义。特定机型的历史值不应作为通用默认值。

```bash
read -rp "本机核实的模式 " GO2_ALLOWED_MODES
read -rp "本机核实的状态标记 " GO2_ALLOWED_STATE_MARKERS
export GO2_ALLOWED_MODES GO2_ALLOWED_STATE_MARKERS
./go2 mapping
```

打开 [本机建图网页](http://127.0.0.1:8091)。确认扫描和位姿持续更新，用原厂手柄行走。保存前在拐角、门口核对墙线与走廊方向。完成后点 **Save**，输入新地图 ID，如 `floor1`，确认保存成功。用 Ctrl+C 结束终端 A 中的前台部署，等待关停完成再换模式。地图 ID 用英文字母或数字开头，可含 `-`、`_` 和 `.`，目标点名称可以使用中文。

| 目的             | 怎么操作                                                                                                                                                                    | 怎样确认                                                                                                           |
| ---------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------ |
| 从早先状态重新建 | 打开 **Checkpoints**，选较早的正常快照并回退。必要时切换到全部历史。把狗放在该快照已知的空地上，确认位置并点 **Robot ready: localize and resume mapping**                   | 预览期间没有经过验证的实时位姿。恢复到建图模式、激光对齐后再走。手动保存点用 **Save checkpoint now**               |
| 从另一处续建     | 结束前一次部署。把狗放在已保存地图的已知区域，运行 `./go2 continue floor1`                                                                                                  | 等全局重定位完成，核对位置和朝向，再进入未建区域。用新 ID 另存。无需选择检查点                                     |
| 局部更新         | 在手柄建图模式打开 **Maps → Local rebuild**，选源图，圈出局部并闭合，点 **Prepare local rebuild**。把狗放到选区外保留的已知空地，确认后点 **Localize and start rebuilding** | 先定位，再实际进入框内重扫，另存新图。框外的远距离观察可能无法保存。避免截断唯一走廊，若报图不连通则缩小或调整选区 |

默认每增加 30 m² 且距上次保存至少 25 秒时触发自动检查点，有覆盖数据时另有 60 秒周期策略。滚动保留 15 个。检查点用于恢复建图进度，导航请使用明确保存过的地图。参数见 [settings.yaml](settings.yaml)。

## 记录目标与预览

**终端 A**　手柄建图关停后，将 Go2 放在地图覆盖范围内，运行 `./go2 navigation floor1`。此时可以定位、记录目标、检查规划，底盘自动运动关闭。核对网页里激光是否贴合墙面，尤其注意相似走廊、掉头后的位置和朝向。若有多个可能位置，请在网页完成位置核对再继续。

**终端 B**　另开终端，进入同一克隆，用相同的 `GO2_INDOOR_HOME` 和专网网卡。以下三个名字仅作示例，每走到一个实际目标位置停稳后才执行对应的 `mark`，不要在原地一次录三个。

```bash
read -rp "与终端 A 相同的专网网卡名 " GO2_NETWORK_INTERFACE
export GO2_NETWORK_INTERFACE
./go2 status
./go2 mark floor1 入口
# 手柄移动到下一处，停稳后再记
./go2 mark floor1 转角
# 手柄移到房间并停稳
./go2 mark floor1 房间
./go2 list floor1
```

- 也可以在定位完成后用 `./go2 mark floor1 名称 X Y YAW` 记录核实过的地图坐标。`X Y` 单位为米，`YAW` 单位为弧度。参数相对 `map` 坐标系。重记同名点会保留历史，使用最后一条。
- `./go2 status` 应显示正确的地图、`localization` 为 `ready` 及可信的实时位姿。地图另存后，使用新 ID 并重新核对目标位置。
- 回到希望的出发点后，运行 `./go2 plan floor1 入口 转角 房间`。可调整顺序、重复地标、只选一站或最后再回入口。只规划时**不会使能底盘**。预览第一段从当前位置出发，之后从上一站规划到下一站。打开输出的 `route.html` 检查路线是否穿墙、走错走廊或经过临时封闭区域。

## 执行与停车

仅用于已按 [实机流程](../../README.md#hardware) 完成适配的同型机器人。现场需要专人全程随行、可立即用原厂手柄接管和急停。确认无充电线、站稳、转弯及所选路线畅通。先选一个近点试走，确认到点停车后再测试多点。请勿把运动授权保存在启动文件中。

1. 终端 A 先用 Ctrl+C 结束只定位的部署。保留本次已核验的网卡、模式、状态标记和校时。当前受控多点配置使用一个实测模式及经典步态标记集合 `100,2010`，执行时要求 `2010`。这两个值只是该适配所支持的条件，遇到不同固件或未知值请查清后再适配，不能靠照抄数值放行。
2. 只有操作员完成上述确认后，才在终端 A 临时开启受监督的部署。按提示分别输入 `I_UNDERSTAND_GO2_CAN_MOVE` 和 `I_APPROVE_GO2_STAGED_NAV2_MOTION`。启动时底盘仍为 `DISARMED`。

```bash
(
  export GO2_OPERATOR_PRESENT=1 GO2_ALLOW_MOTION=1
  read -rp "确认理解底盘可能运动 " GO2_SAFETY_ACK
  read -rp "确认本次现场监督导航 " GO2_STAGED_NAV2_RUNTIME_ACK
  export GO2_SAFETY_ACK GO2_STAGED_NAV2_RUNTIME_ACK
  ./go2 navigation floor1 --supervised
)
```

3. 终端 B 再看一次 `./go2 status`，重新预览并核对现在的位置和路线。以下 **`--execute` 会请求底盘运动**，仅执行已现场确认的范围。假设第一个近点叫「入口」，单点命令为 `./go2 plan floor1 入口 --execute`。确认停车、步态和后段路况后，可用 `./go2 plan floor1 转角 房间 --execute` 串联余下两点。
4. 正常取消可在终端 B 输入 `stop` 后回车，或按 Ctrl+C。紧急时优先使用原厂急停，核对停稳并保留日志。结束后在终端 A 按 Ctrl+C 等待关停。不要在另一个终端手动发速度或并发下发其他导航任务。

每段从实际位姿重新规划，上一站收到对应任务的 `SUCCEEDED` 才继续。停止、取消、超时、定位丢失或换图会中止后续派发，并尝试解除本次控制和取消本次未完成的导航。超时会按每次规划的路程和当前限速自动计算。状态不明时先现场确认，恢复后仅选择剩余点重新预览。

**途经点命令**　`./go2 plan floor1 入口 转角 房间 --through` 可检查全部路径。执行时仅在上述受监督环境中追加 `--execute`。服务会收到含两个途经点和一个终点的单次请求。原命令不加 `--through` 时仍然逐站核对到达。

**超时怎么算**　逐站模式每站重算，连续模式用整条路径的规划长度。用有效线速度上限和 0.15 m/s 中较小的值估算，速度查询无可用读数时用 0.15 m/s。时间预算为预计行驶时间的 1.6 倍，加 45 秒和每个中间途经点 12 秒，向上取整，至少 90 秒。例子为 96 米、0.15 m/s、两个途经点，共 1094 秒。没有固定的长路线时间上限。终端可以用 `--leg-timeout 秒数` 手动指定。日志 `budget` 和 `goal_request` 可核对时间预算。此设置只影响任务时限，底盘看门狗和取消响应独立工作。

默认导航速度请求上限为 0.15 m/s（0.30 m/s 的 50%），底盘转速上限 0.40 rad/s。点间暂停仅在显式启用的受监督配置、控制有效且零速输入新鲜时保持经典步态。看门狗、故障、解除控制和退出仍走停止路径。激光参与避障，D435i 不参与本配置的代价地图。

### 经典步态

在已核验的 Go2 上，手柄切到经典行走后，`SportModeState.error_code` 显示 `2010`。实机记录中，普通零速暂停能保留这个值，`StopMove` 停车后却常回到 `100`。这两个数是本机状态标记，和 `mode`、步态编号、SDK 命令号各自独立。手柄操作与 SDK 请求能否得到相同结果，取决于本机固件。

停止旧部署，更新干净的克隆，在原 `GO2_INDOOR_HOME` 下重跑 `./go2 setup --client`（只用命令行可用 `./go2 setup`）。继续用上面的受监督流程，无需改地图、地名或 Client。仅更新前端不会更新底盘程序。

| 现场情况                             | 适配器和导航任务的行为                                                                                                                                      |
| ------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 手柄建图、只读定位、预览、启动或退出 | 不主动选择步态                                                                                                                                              |
| 确认执行任务                         | 静止且已稳定显示 `2010` 时直接沿用。若稳定显示 `100`，在底盘仍解除控制时请求一次 `ClassicWalk(true)`。必须读到新一轮稳定的 `2010`，才进入原有的零速准备流程 |
| 同一任务的中间站                     | 继续使用当前控制权，正常停顿保持零速，不重复切换。连续途经仍只发一个导航请求                                                                                |
| 正常到达终点                         | 先确认停车并解除控制，再看新的状态。如果回到 `100`，尝试恢复一次并核对 `2010`。如果固件已保留 `2010`，跳过切换                                              |
| 取消、断连、故障或行走中丢失 `2010`  | 停止并让出控制，不自动恢复步态或续走。现场查清原因后再明确下发任务                                                                                          |

首站若请求被拒、回执缺失或约 2 秒内无法确认 `2010`，本次不下发行走目标。终点已到达且停车成功，但恢复未确认时，Client 会分开提示。没有后台反复切换，也不会模拟遥控器按键或改写固件。需要沿用手柄时，在终端 A 启动部署前设置 `export GO2_INDOOR_CLASSIC_WALK=manual`。改回自动用 `unset GO2_INDOOR_CLASSIC_WALK` 并重新启动受监督部署。

**首次实机复核**　先只读确认本机的标记含义、定位和手柄接管，再按上面的现场流程执行一个近点。核对起步、到站、停车后的实际状态，接着复核第二条新任务以及取消。`routes/*/events.jsonl` 中 `classic_ack` 只说明请求已应答。`classic_ready` 才代表底盘回读到 `2010`，`requested=false` 表示沿用现有步态。`classic_unconfirmed` 表示到站后未确认恢复。离线测试覆盖控制逻辑，常规 `./go2 demo` 使用内存中的模拟底盘，实机固件效果需分别核实。

## 服务与任务接口

| 层次        | 代码                                                                                               | 做什么                                                       |
| ----------- | -------------------------------------------------------------------------------------------------- | ------------------------------------------------------------ |
| 实机适配    | 本仓库 `go2_chassis`、`go2_sensors`、`urdf/`                                                       | 接入底盘、雷达、里程计和坐标系，保留手柄接管与看门狗         |
| 点云转换    | [service-pcld2lscan-rbnx](https://github.com/syswonder/service-pcld2lscan-rbnx)                    | 从校时后的点云生成激光扫描                                   |
| 建图定位    | `robonix.service.mapping`（主仓 `services/mapping`），实例 `mapping`                               | 建图、检查点、增量、局部重建、定位和网页                     |
| 导航        | [robonix.service.navigation](../../../../services/navigation)，实例 `nav2`                         | Nav2 单点和连续途经，共用任务查询、取消及速度管理            |
| Client 对话 | [官方 Client](https://github.com/syswonder/robonix-client)、Liaison、[室内 Pilot](indoor_pilot.py) | 将文字与最终语音转写解析为本图路线，报告进度并处理取消       |
| 多点任务    | [route.py](route.py) 和 [staged_nav.py](staged_nav.py)                                             | 目标名称转为本地图坐标，按顺序逐站核对或发出一个连续途经任务 |

同学做任务测试可以直接在已启动的部署上调用 `./go2 plan 地图ID 点1 点2 点3`。规划通过后按现场流程决定是否追加 `--execute`。进程返回 0 表示所请求的**规划或执行**完成，130 表示操作员中断，其他非零值表示未完成。以本次 `events.jsonl` 中的 `route_complete` 核对实际执行，`preview_complete` 只表示规划完成。需要接已有任务框架时，应保留单一派发者，参考 `staged_nav.py` 中的 Atlas 服务发现、任务 ID 和取消处理。预览调用 Nav2 规划动作，不下发运动。

这条坐标路线无需单独安装语义导航技能或 Robonix Client。原有的 `semantic_navigation` 用于将中文语义任务对应到已验证地标，有独立的地标和语音配置，见[根目录说明](../../README.md)。`--client` 使用单独的室内 Pilot，和命令行共用 `mark` 点表，不替换根目录默认部署。室内配置保留本机 `client_gateway`，没有打开网页底盘摇杆遥控。

## 排查与证据

- 用 Ctrl+C 结束前台部署，等终端返回后再启动下一次。启动进程按顺序关闭各组件，正常退出不需要再开一个终端执行 `rbnx shutdown`。每次会话的 `shutdown.log` 记录退出码，仿真详情见 `boot.log`，实机详情见 `rbnx.log`。
- `./go2 versions` 打印当前 Go2 提交及配套源码的完整版本。`./go2 doctor` 只查主机工具与构建结果。`./go2 status` 查看运行中的地图、位姿、建图面积和最近的检查点。
- 首次编译失败先看最早的缺项。内存不足时降低并发。网络受限可用本地镜像。若系统不允许 Bubblewrap 创建命名空间，请使用支持用户命名空间的工作站，保留示例与实机的隔离。
- 网页没有数据时，检查终端 A 打印的目录中的 `identity.log`、`stamp.log`、`state.log`、`cloud.log`、`rbnx.log`。校时证据在本仓库 `logs/go2-readonly/`。不要同时运行两个部署占用相同的网页、Atlas 或 ROS 资源。
- 位置异常时停下，核对网页激光与墙线、地图 ID、定位状态和实际朝向。路线中断后不要盲目重试。若某段走廊已弯曲，可先回到形变之前的检查点，或从正常源图选择局部重建。
- 更新源码后，`setup` 会把已管理的旧构建放到 `services/previous-*/`。新构建验证后可检查这些目录并手动清理已不需要的构建副本。请保留地图、点表和运行记录。
- 默认数据目录下，`state/maps/` 保存地图，`state/checkpoints/` 保存检查点，`state/waypoints/` 保存各图点表，`runs/` 保存启动清单和日志，`routes/` 保存路线记录和预览，`demos/` 保存隔离示例。地图、点表、预览、网络证据和运行清单可能包含现场信息，请勿直接上传。
- [适配补丁](patches/) 以当前主仓和[外部依赖](sources.json)为基础。修改包括室内专用的 `robonix/service/navigation/navigate/through` 契约、本地语音输入、原生服务启动关停、Go2 建图转向与续建参考匹配、扫描补充、导航栅格和受监督零速处理。只对建图补充近期扫描中的缺失方向，实时有效观测优先。导航的实时激光保持独立。补丁保留各上游文件的版权与许可证，Robonix 和建图服务为 MulanPSL-2.0，导航和点云转换服务为 Apache-2.0，slam_toolbox / Karto 参见[上游声明和各文件头](../../THIRD_PARTY.md#optional-indoor-profile)。全部在本机构建，不在此分发上游二进制。
