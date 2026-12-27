# 山猫室外部署

本目录保存部署清单、现场参数、启动脚本和离线测试。雷达原语在 `../../primitives/lidar`，其余原语、定位、建图、导航和 Robonix 源码使用主仓 对应目录（`primitives/`、`services/`、`system/`）。

在本地停止现有服务后，在主仓根目录增量编译。地图、标注、日志和私密配置保留。

在山猫的本目录执行：

```bash
bash scripts/start_navigation.sh
```

脚本加载环境并调用 `rbnx boot`，不控制底盘。 底盘模式、步态和站起操作由用户在网页“详细信息 → 底盘控制”中手动执行。

启动 5 秒后报告一次当前原因，不等待导航就绪。 Scene 默认加载最近保存的实采地图；IMU 缺失时后台重试，网页继续运行。 实际执行导航仍需满足定位条件。

停止统一用：

```bash
bash scripts/stop_navigation.sh
```

脚本先向前台启动器发 `SIGINT`（等同 Ctrl+C），等它收尾最多 60 秒；仍在就调用一次 `rbnx shutdown`； 最后检查是否还有服务进程，残留就列出 PID 并返回非零，不自动强杀。 启动器现在用 `exec` 直接替换成 Python，只有一个进程，Ctrl+C 不会再只杀掉外层的 flock。

不要在 boot 未退出时另开终端再跑 `rbnx shutdown`：两条收尾并发会得到 `shutdown refused ... stale/mismatched process groups`，状态文件被保留。

当前仅使用 `robonix_manifest.yaml`，允许实际运动和步态切换。 Scene 端口读取 `run/scene.port`，首次默认 `50108`，由同步脚本的 `--scene-port` 参数修改。网页路径为 `/outdoor`，相机页面为 `/cam`。

室外程序在 ROS domain 80，本体通信在 domain 0。位置和速度来自室外定位， 不使用本体 `/ODOM`。默认使用激光雷达避障，步态区段来自已录制道路。 Nav2 参数见 `config/outdoor_nav2.yaml`，清单中的策略参数会覆盖对应默认值。 同事的室内直行配置保存在 [config/reference/](config/reference/README.md)，当前室外服务不加载。 地图和采集记录位于 `data/outdoor_mapping`，运行日志位于 `run`。

当前建图记录原始 RTK 天线坐标，导航使用 `estimator_mode: rtk` 直接读取同一位置， 不使用惯性位置融合、位置外推或 11cm 补偿。IMU 只提供航向和角速度，沿用已保存的航向校准； `antenna_xy_m: [-0.11, 0.0]` 保留安装信息。地图与导航的位置参考点必须一致。

首次安装需要 ROS、drdds、雷达驱动、Nav2（含平地转向插件 `nav2_rotation_shim_controller`）、Rust、uv 和本目录的 `.venv`。 GNSS 差分参数在 `config/gnss.base.yaml`，密码在权限为 600 的 `config/secrets.json`；安装参数和真实楼梯效果仍需现场核对。

## Robonix Client（可选）

保持 `bash scripts/start_navigation.sh` 在第一个终端运行。确认 Scene 能打开后，在山猫的另一个终端进入本目录，选择一种方式：

- 无模型：`python3 scripts/start_client.py`。浏览器打开 http://127.0.0.1:7860/ → Studio → Outdoor Scene → Direct。若使用 Proxy，从 Scene 首页切换到室外地图。用地图选点、预览、执行。此模式不提供文字规划。
- 文字任务：优先使用仅当前用户可读的 `config/secrets.json.pilot`（权限 600，JSON 字段为 `UPSTREAM`、`MODEL`、`API_KEY`，三项整组读取，只传给 Pilot）。没有该文件时，在第二个终端单独配置 `ROBONIX_VLM_UPSTREAM`（OpenAI 兼容 API 基地址）、`ROBONIX_VLM_MODEL`、`ROBONIX_VLM_API_KEY`，运行 `python3 scripts/start_client.py --chat`。只用受信任且获准接收任务及地图上下文的模型，不把密钥写入仓库或命令行参数。Client 连接 `127.0.0.1:51551`，先发“只列出当前室外地图可用地点，不执行导航”。确认地图、定位和现场条件后，才向唯一匹配的地点发导航任务。任务接受不代表到达，核对导航终态。

Client、Gateway 和任务组件只监听本机。手动速度控制未启用；**Scene 执行和文字任务仍能让真机移动**。启动脚本不下发任务，不切模式或步态。先在任务端取消并确认停车，再 Ctrl+C 退出 Client，最后停止导航；关闭网页或退出 Client 不是停车操作。

### 调速与选点

底盘配置的 `max_speed_mps`、`max_angular_speed_rps` 通过清单引用传给导航，两级底盘桥、导航守卫和 Nav2 使用同一组上限。定位和建图共享原点，Scene 与导航共享两种到达容差。引用在 Robonix 清单解析时展开，不在 ROS 参数文件中使用 YAML 别名。

在 Client 对话中明确指定地形，例如“把平地速度调到 0.5 米每秒”或“把楼梯速度恢复默认”。两种速度互不联动，重启从 `flat_speed_mps` 和 `stairs_speed_mps` 读取。未验证的楼梯速度不代表安全通行速度。平地前视距离和切弯误差在同一份清单的 `flat_lookahead_min_m`、`flat_lookahead_max_m`、`flat_cut_tolerance_m` 中配置。

### 仿真回归（不启动实车）

实车仿真位于单独的仿真工作区，不在本目录内。迁移后按该工作区的说明启动， 再在本目录执行 `python3 scripts/start_client.py --simulation`。核对模拟 Atlas 端口 **51651**，开新对话发“导航到快递点”。只演示这条固定测试指令；Robonix 自带的 fake VLM 按 `tests/client_scenario/delivery-zh.yaml` 返回计划，地点、地图 版本和路线来自实时 Scene，不是通用语义理解。模拟模式只用 mock-demo、模拟底盘和 ROS 域 176。

### 在新环境安装

需要工作区根目录下有 `robonix-client`、`robonix` 和已构建的室外部署。服务停稳后，从本目录执行：

```bash
source scripts/environment.sh
(cd "${ROBONIX_CLIENT_ROOT:-$ROBONIX_SOURCE_PATH/../robonix-client}" && uv sync --frozen --python 3.12 --no-dev)
(cd "$ROBONIX_SOURCE_PATH" && cargo build --locked --bin robonix-atlas --bin robonix-executor --bin robonix-pilot --bin robonix-liaison)
ROBONIX_GATEWAY_PYTHON=/usr/bin/python3 rbnx build -p "$ROBONIX_SOURCE_PATH/services/client_gateway" --no-update-check
```
