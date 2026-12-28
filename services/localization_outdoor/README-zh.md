# Robonix 室外定位服务

[English](README.md) | **简体中文**

本服务使用 GNSS 和 IMU 消息估计机器人室外位姿与速度。串口和 RTK 差分连接由传感器原语负责，定位服务向 Mapping、Navigation 与 Scene 提供 ROS 2 里程计、地图位姿、TF 和就绪状态。

## 输入与输出

| 输入 | 契约和含义                                                                                                                                                                                             |
| ---- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| GNSS | 同一 provider 的 `robonix/primitive/gnss/{fix,rtk_status,velocity}`。定位点是天线的 WGS84 坐标，速度为接收机报告的 ENU 水平地速，中央 `gnss/msg/GnssStatus` 提供解状态、历元关联、差分龄期和测速精度。 |
| IMU  | 同一 provider 的 `robonix/primitive/imu/{imu,angular_velocity,status}`。姿态消息中断时，独立陀螺仪数据仍可提供新鲜角速度。ESKF 还需要 `robonix/primitive/imu/inertial`。                               |

通过 `provider_ids.gnss` 和 `provider_ids.imu` 在 Atlas 发现输入，也可用 `topic_remap` 显式绑定话题。优先使用接收机报告的测速精度。只有部署侧有实测误差界限时才填写 `velocity_accuracy_mps` 并设为 `velocity_accuracy_confirmed`。升级时核对 GNSS 驱动和 Robonix 中央 schema 版本。

| 输出                                  | 含义                                                                                                                                  |
| ------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------- |
| `robonix/service/localization/odom`   | `nav_msgs/msg/Odometry`，父坐标系为 `odom`、子坐标系为 `base_link`。ESKF 模式的速度可以来自滤波估计。                                 |
| `robonix/service/localization/pose`   | `geometry_msgs/msg/PoseWithCovarianceStamped`，车体在 `map` 中的位姿。                                                                |
| `robonix/service/localization/status` | `std_msgs/msg/String` 内的 JSON，包含导航和采集就绪、RTK 等级、航向、速度和诊断。详见 [map/odom 配对位姿](docs/navigation-cycle.md)。 |
| TF                                    | 此实例负责动态 `map → odom` 和 `odom → base_link`。只有静态 IMU 安装变换也归本实例发布时才打开 `publish_imu_tf`。                     |

## 估计模式与航向

- **默认 legacy。** 积分接收机报告的水平地速，并使用修正后的 IMU 航向。局部与地图输出均使用配置的车体和北向基准。
- **legacy 加 `imu.course_heading: true`。** 指南针只提供初始对准，之后由陀螺仪积分。连续收到有效 RTK 固定解约 1 秒，且前向运动满足条件后，使用去除天线杆臂转动影响的 GNSS 地速方向修正航向。每个 GNSS 历元最多修正一次，速率上限为 3°/s。浮点解、低速、测速精度不足、急转或方向差异过大时跳过修正。适用于沿车体纵轴行驶。陀螺仪间隔超过 0.5 秒会阻断输出，需重新初始化定位进程。此选项默认关闭。
- **ESKF。** 使用 15 状态滤波器做惯性传播，以水平 GNSS 位置和速度、磁航向观测辅助更新。IMU 原语须使用惯导设备档位。默认初始化需要 5 秒静止 IMU 数据和 2 秒可用 RTK。RTK 失锁时可继续输出惯性估计，误差随时间增长，就绪状态单独报告，恢复由 `fusion.recovery_id` 标识。导航可据此重规划，到达仍需 RTK 确认。此模式不估计 GNSS 高程或楼层。
- **RTK 对照。** `estimator_mode: rtk` 直接输出接收机的天线位置，省略杆臂补偿和历元间外推。部署选型见[配置定义](config.spec)。

## 部署与地图绑定

实测 `base_link` 到天线的 `antenna_xy_m`，标定 `imu.base_from_imu_rotation` 和北向修正，并为现场配置固定 WGS84 `origin`。[部署示例](config/deployment.example.yaml)提供参考值，标定与反馈确认应按实际安装填写。

```bash
source /opt/ros/humble/setup.bash
bash scripts/build.sh
```

构建依赖 Robonix API/codegen、ROS 2 Humble、colcon 和 NumPy，并根据中央契约生成 ROS 2 `gnss` bindings。可用 `LOCALIZATION_PYTHON` 指定兼容解释器。在整机部署目录运行 `rbnx build` 和 `rbnx boot`。Driver INIT 解析数据 provider 并启动进程，激活后仍须等输入有效并满足时效要求才会就绪。

新建 `base_link` 地图时，初始部署设置 `require_map_reference: false`，并让 Mapping 使用同一 WGS84 原点。等 `capture_ready` 后开始录制。在已有地图上执行导航时，Scene 通过 Driver INIT 和 ACTIVATE 提供已加载地图的 ID、版本和原点。在 `require_map_reference: true` 时，绑定之前暂停里程计和 TF 输出。此流程中，路线坐标代表 `base_link`，Mapping 直接使用已补偿的位姿。

## 测试与诊断

在包的运行环境执行 `PYTHONPATH=. python3 -m pytest -q`。[验证记录](docs/VALIDATION.md)说明虚拟 GNSS/IMU 和 Nav2 的验证范围及硬件覆盖。通过 `imu_stream` 检查输入中断，通过 `fusion` 检查估计有效性、不确定度、失锁时长和 RTK 恢复。
