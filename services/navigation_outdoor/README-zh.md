# Robonix 室外导航服务

[English](README.md) | **简体中文**

本服务接收 Scene 或其他客户端提供的有序室外参考路线，使用 Nav2 和实时传感器数据做局部规划与避障，再向外部底盘发送经过守卫检查的速度指令。Mapping 提供参考路线，Localization 提供位姿和就绪状态，Scene 绑定已加载的地图并显示任务进度。

## 构建与部署

使用 Ubuntu 22.04、ROS 2 Humble，以及中央目录包含室外导航契约的 Robonix。安装 Nav2 规划器、控制器、Regulated Pure Pursuit 控制器、速度平滑器和生命周期管理器，以及用于雷达投影的 `pointcloud_to_laserscan`。在兼容 ROS 的 Python 环境中安装 Robonix API、NumPy、PyYAML、Pillow 和本包的 `robonix` 可选依赖。

```bash
source /opt/ros/humble/setup.bash
bash scripts/build.sh
```

构建生成 gRPC/MCP bindings。可用 `OUTDOOR_SERVICE_PYTHON` 指定兼容 ROS 的 Python。将[部署示例](config/deployment.example.yaml)合入整机清单，再将 [Nav2 参数示例](config/nav2_params.example.yml)复制到部署目录。`params_file` 相对整机清单解析。在整机目录先运行 `rbnx build -f robonix_manifest.yaml`，再运行 `rbnx boot -f robonix_manifest.yaml`。启动入口先运行 bridge，由 Driver INIT 解析依赖并启动导航链。

| 配置                                             | 核对内容                                                                                                             |
| ------------------------------------------------ | -------------------------------------------------------------------------------------------------------------------- |
| `provider_ids.cloud`                             | 实际雷达 provider、消息坐标系及传感器到车体的 TF。                                                                   |
| `provider_ids.localization`                      | ROS 里程计和定位就绪状态的 provider。可通过 `topic_remap` 显式绑定单个话题。                                         |
| TF 和里程计                                      | 新鲜的 `map → odom → base_link` 变换和速度反馈。每条动态 TF 只配置一个发布者。                                       |
| `velocity_output_topic`、`policy.motion_enabled` | 默认输出到非运动话题 `/robonix/nomotion/outdoor_cmd_vel`，并禁用运动。实车执行时绑定底盘实际输入，并核对配置与反馈。 |

### 可选的 Ranger Mini V3 控制器

直接使用 [Ranger 导航服务配置](config/deployment.ranger.yaml) 和包内的 [Nav2 参数](config/nav2_params.ranger.yml)。标准配置仍使用原生 DWB。

1. 本服务位于 Robonix 源码树的 `services/navigation_outdoor`。用配置文件中的服务项替换整机清单 `service` 列表中原有的 `outdoor_execution`。配置按实车绑定 `mid360_lidar`、`localization_outdoor`、`/outdoor/tf` 和 `/tf_static`。
2. 安装 colcon、支持 C++17 的编译器和 `ros-humble-nav2-dwb-controller`。在整机目录执行 `OUTDOOR_BUILD_RANGER_DWB=1 rbnx build -f robonix_manifest.yaml`。
3. 配置默认禁止运动，指令发往非运动话题。归档车辆没有单独的底盘就绪服务。实车启用前核对底盘、安装位置、标定、反馈及速度话题，确认项应以该车实际验收结果为准。

12 月 18 日运行配置中，非零转向指令的最小角速度是 0.01 rad/s。零指令保持为零，±0.003 会被抬到 ±0.01。若未显式配置 `policy.min_angular_speed_rps`，Ranger 默认使用 0.01，标准配置仍为 0。`FollowPath.min_speed_theta` 与 `policy.nav2_angular_deadband_rps` 均保持 0。执行器与 DWB 的停车阈值分别为 0.10 和 0.03 m/s，点云和 Nav2 的坐标变换容差分别为 3 和 0.2 秒。启动后可在运行目录核对 `runtime.json` 与 `effective_nav2.yaml`。

该配置已启用两项输入优化。仅当 `livox_frame` 到 `base_link` 的变换已包含雷达离地高度时启用 `ranger_mid360`。它剔除无效零点，并检查车前 1～2 米范围内第 2、3 线的孤立弱回波。细小、深色障碍物需要现场验证。

`low_latency_inputs` 让转向、速度、定位和扫描只保留最新数据。有效扫描会立即经过楼梯模式检查再转发，仅网页点云预览限为每秒 4 次。状态接口及任务记录中的 `input_age_s` 可查看各路数据的年龄。Ranger 示例按这套链路设置了 0.14 秒预测延迟，实车运行前需复测 `/navigation/controller_command` 上 20 Hz 的平滑指令到实际转向的延迟。订阅 `/experiment/controller_pose` 可录制控制器输入位姿。

选择 Ranger 延迟补偿控制器后，无步态区段的路线按实车方式规划。先将简化后的路线分成每段最长 4 米的短段，向前约 6 米，逐段用 NavFn 规划。下一段从上一段的实际终点接续。普通中间点被占用时，只在 1 米内寻找替代点。保留规划器给出的绕障路径，不做全图选点或额外拉直。远处终点可在图外，若当前短段超出地图或地图已满 3 秒，则等待重规划。

Ranger 默认使用 200 × 200 米、分辨率 0.1 米的滚动地图。部署配置优先，若已使用旧示例，请删除或替换原有的 20 米配置。

## 路线执行

- 平地示例使用 NavFn 局部规划、DWB 计算速度。示例的 10 Hz 是控制循环频率。`policy.replan_hz` 设置跟踪时的定时重规划频率（默认 1 Hz，山猫室外清单为 2 Hz），无有效路径或引导点变化时可以提前规划。新旧路径基本一致时可继续使用控制器当前路径。
- 平地从沿路投影开始逐步延长候选弦线。`flat_lookahead_min_m` 与 `flat_lookahead_max_m` 默认 2～20 米，先取沿路达到最小前视距离的第一个采样点，即使切弯偏差已超过 `flat_cut_tolerance_m`（默认 0.5 米）也保留该点；未超限则继续延长至最后一个合格点。调小最小前视距离更贴合弯道，调大则给弯道绕障留出更多空间。只有步态切换点和终点不可跳过。每个切换点先停稳，只在确认平地步态后对准下一段。进楼梯先对准并停稳再切楼梯；出楼梯先切平地再对准并停稳。
- 弦线只选目标。图外目标用图内连通候选，实际绕行交给 NavFn，无路不沿弦线行驶。滚动图原点可以移动，但规划前后地图必须新鲜，路径必须留在实时窗口内。
- `flat_speed_mps` 与 `stairs_speed_mps` 是两个独立的会话初值，共用 `max_speed_mps`。通过 MCP 或 gRPC 调用 `get_speed_limit`、`set_speed_limit(terrain, speed_mps)`、`adjust_speed(terrain, direction)`。修改必须指定平地 `flat` 或楼梯 `stairs`，重启恢复初值。
- 任务携带地图 ID、版本和原点时，路线与这组地图身份绑定。Scene 下发前会向 Mapping 核对地图身份。`base_link` 路线支持经标定的天线偏移，历史天线路线沿用零偏移兼容检查。
- 可选的足式步态切换要求显式路线区段、底盘步态指令接口和实测步态确认。楼梯模式在楼梯区段及缓冲范围暂停局部避障，沿参考线跟踪。速度守卫继续检查真实扫描和定位时效。该模式需按实际底盘单独验收。
- 定位短时转入惯性估计且仍就绪时，可继续已有任务。新任务等待 RTK。惯导到点需等待 RTK 确认，恢复校正也可能触发旧控制目标释放和重规划。

## 接口

中央 `robonix/service/navigation_outdoor` 契约通过 gRPC/MCP 提供 `follow_reference`、`status`、`cancel`、`stop`。Executor 通过强类型的 `follow_reference/status` 和 `follow_reference/cancel` 跟踪或取消执行。`costmap` 发布 ROS 2 占用网格。详见[请求与生命周期说明](CAPABILITY.md)。

直接下发时使用 `frame_id: map`、最多 4096 个有限坐标的参考折线点、与末点完全相同的目标，以及 32 位小写十六进制 `request_id`。相同请求重试时复用 ID。新任务须等上一个任务释放运动控制。取消受理后仍需确认停车，以执行状态 `succeeded` 为到达依据。

语义目的地任务先由 Pilot 调用 Scene 的 `list_outdoor_targets` 和 `resolve_outdoor_target`，再将返回的 `execution_json` 传作 `follow_reference.request_json`。Executor 跟踪该次执行。Pilot 到实车的完整链路仍待现场验证。

## 测试与诊断

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH=. python3 -m pytest -q
```

隔离测试范围见[验证记录](docs/VALIDATION.md)，网页对接见 [Scene 集成说明](docs/WEB_TESTING.md)，执行数据的采集和取回见[记录说明](docs/RECORDING.md)。
