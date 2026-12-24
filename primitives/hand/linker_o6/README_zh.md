# LinkerHand O6 灵巧手 primitive

*[English](./README.md)*

`robonix.primitive.linkerbot.linker_hand_o6.hand` —— Robonix 灵巧手 primitive， 支持 LinkerHand O6（及 BeingBeyond D1 兼容手）六轴控制，纯 gRPC，不依赖 ROS 后端，也不内置任何厂商 SDK。

## 能力契约

| 契约                                             | 传输 | 作用                          |
| ------------------------------------------------ | ---- | ----------------------------- |
| `robonix/primitive/hand/info`                    | gRPC | 轴布局（`JointInfo[]`，6 轴） |
| `robonix/primitive/hand/move_joint`              | gRPC | 按轴名设置位置                |
| `robonix/primitive/hand/set_joint_speed_limits`  | gRPC | 按轴设置速度上限              |
| `robonix/primitive/hand/set_joint_torque_limits` | gRPC | 按轴设置力矩上限              |
| `robonix/primitive/hand/get_state`               | gRPC | 新采样位置、运动标志与故障码  |

生命周期契约 `robonix/lifecycle/driver` 由框架提供。上述手部契约均为 robonix 源码树中的全局契约；本包只携带一个消费侧契约 `robonix/primitive/jaka/rs485`（不在 manifest 的 `capabilities:` 中声明），用于 通过其他 provider 的 JAKA RS485 通道驱动手。

## 传输方式

`transport`（或 `bus`）选择链路，默认自动判断：

| 传输         | 选择条件                    | 链路                                                                        |
| ------------ | --------------------------- | --------------------------------------------------------------------------- |
| `can`        | 默认                        | 直接 SocketCAN，`python-can`（O6 或 BeingBeyond D1）                        |
| `rs485`      | 配置了 `modbus_port`/`port` | USB/串口 RS485，Modbus RTU，`pymodbus`                                      |
| `jaka_rs485` | 配置了 `arm_provider_id`    | 经 JAKA 控制器末端 RS485 通道，通过 `robonix/primitive/jaka/rs485` provider |

环境变量回退：`O6_HAND_TRANSPORT`、`O6_HAND_TYPE` / `D1_HAND_TYPE`、 `O6_HAND_CAN` / `D1_HAND_CAN`、`O6_HAND_PORT`、`O6_HAND_BAUD`、 `O6_HAND_ARM_PROVIDER`、`O6_HAND_RS485_CHN`。初始化可选 `speed` / `torque` （6 个值）；任一值大于 1 时按固件 0..255 处理并除以 255。

## 轴顺序（固件顺序）

| #   | 名称               | 手指   | 类型   |
| --- | ------------------ | ------ | ------ |
| 0   | `thumb_cmc_pitch`  | thumb  | bend   |
| 1   | `thumb_cmc_yaw`    | thumb  | oppose |
| 2   | `index_mcp_pitch`  | index  | bend   |
| 3   | `middle_mcp_pitch` | middle | bend   |
| 4   | `ring_mcp_pitch`   | ring   | bend   |
| 5   | `pinky_mcp_pitch`  | pinky  | bend   |

## 单位

所有 gRPC 值均归一化到 **[0, 1]**：位置 `1` = 弯曲（`0` = 伸直；`thumb_cmc_yaw` `1` = 完全对掌），速度/力矩 `1` = 最大。线协议中位置原始值极性相反（`0` = 完全 弯曲，`255` = 伸直），速度/力矩不反转。

## 构建与测试

```sh
bash scripts/build.sh   # 在 rbnx-build/venv 创建 uv 环境并执行 rbnx codegen
bash scripts/test.sh    # 无需硬件的单元测试
```

`transport: can` 需提前拉起接口（`sudo ip link set can0 up type can bitrate 1000000`） 或设置 `PREFLIGHT_SUDO_PASS`；`transport: rs485` 需将用户加入 `dialout` 组。
