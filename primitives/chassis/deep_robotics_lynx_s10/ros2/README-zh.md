# 山猫底盘原语

由 Robonix 启动，接收通用速度和步态请求，转换成山猫 ROS 2 消息。 不做路线规划，不自动站起或切换控制姿态，不使用本体 `/ODOM`。

| 接口                                        | 用途                                                                                                                      |
| ------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------- |
| `robonix/primitive/chassis/twist_in`        | `/cmd_vel`，通用速度输入                                                                                                  |
| `robonix/primitive/chassis/gait_in`         | v2：`/outdoor/gait_name`，String `flat` 或 `stairs`，仅允许输出时声明                                                     |
| `robonix/primitive/chassis/status`          | `/outdoor/chassis_state`：实测步态、支持列表、切换与运动许可、反馈年龄和阻塞原因                                          |
| `robonix/primitive/chassis/diagnostics`     | `/outdoor/chassis_diagnostics`：来自 `/fault_aggregator` 的故障快照；0x8014 映射为 `joint_position_limit`，未知码保留来源 |
| `set_mode`、`set_gait`、`quadruped/posture` | 仅本机操作员使用的 gRPC 请求，等待设备确认                                                                                |
| `/MOTION_INFO`                              | 从本体通信域转发的实际状态，仅用于原语内部转换                                                                            |

`config` 的 `allow_motion`、`allow_gait` 默认均为 false；仅检查时不创建真实 速度或步态发布者。`robot_domain_id` 默认 0，必须与服务的 `ROS_DOMAIN_ID` 不同。 必须在清单中填写底盘 IPv4 地址 `config.robot_ip`，缺失或格式错误时初始化失败。`robot_port` 默认 30004。单独运行准备工具时须设置 `LYNX_ROBOT_IP`，可选设置 `LYNX_ROBOT_PORT`。 `run_dir` 保存两个桥接进程的日志。

速度转换和本体转发保留为两个进程：前者失效时后者仍会在 0.35 秒超时后发零速度。 实际反馈必须处于 state=17、导航步态和 usage_mode=1，指令才被放行。 两级桥接读取底盘配置 `max_speed_mps` 和 `max_angular_speed_rps`，未配置时均默认 0.4（m/s、rad/s）。禁止倒车和横移。 步态仅允许 0x3002、0x3003；切换时停车并等待反馈由导航服务负责。

INIT 只验证配置和声明接口，ACTIVATE 才启动桥接；DEACTIVATE 和 SHUTDOWN 都关闭桥接。 子进程通过 Robonix SDK 管理，任一桥接退出则停止整个原语；退出发送零速度。 设备锁阻止同一用户在相同本体通信域启动第二份本原语。

离线测试：在原语目录运行 `PYTHONPATH=. python -m pytest tests/`。 `test_gait_dds.py` 需要 ROS 和 drdds，只使用本机隔离通信域 229/230。

`allow_manual` 默认为 false。仅在明确授权、允许运动、gRPC 仅监听回环地址时启用，步态还需 `allow_gait`。导航和校准期间禁止手动操作。`robots/deep-robotics-lynx-s10/deploy/outdoor/scripts/prepare_chassis.py` 仅为兼容旧命令的原语入口；Scene 不执行此脚本。故障快照只作诊断，缺少消息不表示无故障。未改停车和速度保护。
