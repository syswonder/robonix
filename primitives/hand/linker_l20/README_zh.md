# LinkerHand L20 灵巧手 primitive

*[English](./README.md)*

`robonix.primitive.linkerbot.linker_hand_l20.hand` — 灵心巧手 LinkerHand L20 十六轴灵巧手的 Robonix primitive，基于官方 MIT 协议 SDK `linkerbot-hand`（经典 CAN 1 Mbit/s），通过 gRPC 提供契约。同一个包同时支持左手与右手：通过配置 `side` 选择，SDK 在打开设备时校验手侧。

## 能力契约

| 契约                                              | 传输    | 作用                             |
| ------------------------------------------------- | ------- | -------------------------------- |
| `robonix/primitive/hand/info`                     | gRPC    | 轴布局（`JointInfo[]`，16 轴）   |
| `robonix/primitive/hand/move_joint`               | gRPC    | 按轴名控制位置                   |
| `robonix/primitive/hand/move_finger`              | gRPC    | 按 (手指, 类型) 控制位置         |
| `robonix/primitive/hand/get_state`                | gRPC    | 新鲜位置、运动标志与故障         |
| `robonix/primitive/hand/set_joint_speed_limits`   | gRPC    | 按轴速度上限                     |
| `robonix/primitive/hand/set_joint_torque_limits`  | gRPC    | 按轴电流（力矩）上限             |
| `robonix/primitive/hand/set_finger_speed_limits`  | gRPC    | 按手指速度上限                   |
| `robonix/primitive/hand/set_finger_torque_limits` | gRPC    | 按手指电流（力矩）上限           |
| `robonix/primitive/hand/state_joint`              | gRPC 流 | 后台轮询发布的最新轴位置         |
| `robonix/primitive/hand/state_finger`             | gRPC 流 | 按 (finger, type) 聚合的最新位置 |

生命周期契约（`robonix/lifecycle/driver`）由框架提供；以上手部契约均为全局契约，从 robonix 源码树解析。

## 连接与配置

| 键                | 默认值    | 含义                                                                |
| ----------------- | --------- | ------------------------------------------------------------------- |
| `side`            | `right`   | `left` 或 `right`；SDK 发现手侧不符时拒绝打开                       |
| `can_iface`       | `can0`    | USB-CAN 适配器的 SocketCAN 接口                                     |
| `baudrate`        | `1000000` | 固定值；L20 经典 CAN 只支持 1 Mbit/s                                |
| `publish_rate_hz` | `10.0`    | 状态流（`state_joint` / `state_finger`）轮询频率                    |
| `speed`           | –         | 可选 16 元素归一化速度上限，初始化时应用；>1 的值按 0..255 除以 255 |
| `torque`          | –         | 可选 16 元素归一化电流/力矩上限，初始化时应用                       |

环境变量回退：`L20_HAND_SIDE`、`L20_HAND_CAN`、`L20_HAND_BAUD`。

建议提前拉起接口（`sudo ip link set can0 up type can bitrate 1000000`），或设置 `PREFLIGHT_SUDO_PASS` 供自动拉起尝试使用。接口名限 1–15 个 `[A-Za-z0-9_.-]` 字符，`ip` 调用 10 s 超时；接口已 up 但 bitrate 不符时会直接报错，不会静默重配。

## 轴顺序（SDK / 固件顺序）

| #   | 名称             | 手指   | 类型   | 分组行为                                       |
| --- | ---------------- | ------ | ------ | ---------------------------------------------- |
| 0   | `thumb_rotation` | thumb  | oppose | `(thumb, oppose)` — 拇指掌骨旋转               |
| 1   | `thumb_roll`     | thumb  | other  | `(thumb, other)` — 拇指掌骨翻滚                |
| 2   | `thumb_root`     | thumb  | bend   | `(thumb, bend)` — 拇指掌骨俯仰                 |
| 3   | `thumb_tip`      | thumb  | bend   | `(thumb, bend)` — 拇指 MCP 弯曲（含 DIP 联动） |
| 4   | `index_abd`      | index  | sway   | `(index, sway)`                                |
| 5   | `index_root`     | index  | bend   | `(index, bend)`                                |
| 6   | `index_tip`      | index  | bend   | `(index, bend)`                                |
| 7   | `middle_abd`     | middle | sway   | `(middle, sway)`                               |
| 8   | `middle_root`    | middle | bend   | `(middle, bend)`                               |
| 9   | `middle_tip`     | middle | bend   | `(middle, bend)`                               |
| 10  | `ring_abd`       | ring   | sway   | `(ring, sway)`                                 |
| 11  | `ring_root`      | ring   | bend   | `(ring, bend)`                                 |
| 12  | `ring_tip`       | ring   | bend   | `(ring, bend)`                                 |
| 13  | `pinky_abd`      | pinky  | sway   | `(pinky, sway)`                                |
| 14  | `pinky_root`     | pinky  | bend   | `(pinky, bend)`                                |
| 15  | `pinky_tip`      | pinky  | bend   | `(pinky, bend)`                                |

`move_finger` 与 `set_finger_*_limits` 把同一个值写入目标分组的全部轴，其余轴保持不变：如 `(index, bend)` 同时驱动 `index_root` 与 `index_tip`，`(thumb, oppose)` 只驱动 `thumb_rotation`。

## 单位与极性

所有跨 gRPC 的值都归一化到 **[0, 1]**：位置 `1` = 弯曲/收拢，速度/力矩 `1` = 最大。端点语义遵循手部契约：bend 0 = 伸展 / 1 = 弯曲；sway 0 = 向小指侧 / 1 = 向拇指侧；oppose 0 = 中立 / 1 = 完全对掌。

厂商未公开原始位置方向（其百分比归一化并非物理标定），因此各轴极性集中在 `protocol.INVERTED_AXES`，仅在右手 L20（固件 1.0.18，2026-12-29）上标定：10 个 bend 轴反转（raw 255 = 伸展，raw 0 = 弯曲），4 个 sway 轴保持默认（raw 255 = 向拇指侧）；`thumb_rotation`（oppose）与 `thumb_roll`（other）保持未标定默认：raw 255 → 位置 1。左手可能镜像 sway/oppose 极性，以 `side: left` 打开时后端会打印警告，待左手硬件标定后再按侧区分极性表。

限位说明：L20 没有配置值回读（其速度/电流查询返回实时值），因此局部更新限位时基于后端缓存叠加：缓存初值 0.78，由 `set_*_limits` 与初始化配置更新。

## 状态流

`state_joint` 与 `state_finger` 是 gRPC 服务端流（`topic_out` 模式契约）。初始化后后台线程按 `publish_rate_hz` 轮询，每次轮询读取全部 16 轴位置并把最新快照写入缓存；两个流等待下一个新快照并分别输出 `JointState`（逐轴 `name`/`value`）或 `FingerState`（每个 `(finger, type)` 分组的均值）。轮询失败会记录日志并持续重试，不会中断流；旧快照不会被当作新鲜测量。`shutdown` 清空手部句柄时，活跃的状态流会干净退出。`get_state` 仍独立做两次新鲜采样以判断 `moving`。

## 安全

- `on_init` 只读：打开 SDK 会话（身份校验）、读取一次位置用于初始化目标缓存，仅应用配置的速度/力矩上限，全部完成后才发布句柄并启动状态轮询——并发的动作调用不会看到未播种的目标或未生效的限位。
- `on_shutdown` 停止轮询并关闭 SDK 会话，不发送位置指令；手保持最后目标。
- `get_state` 以每轴解码后的 SDK 故障码形式报告故障（如 `pinky_tip: motor_rotor_lock`）。

## 构建与测试

```sh
bash scripts/build.sh   # uv venv（rbnx-build/venv）+ rbnx codegen --mcp + linkerbot-hand SDK
bash scripts/test.sh    # 无硬件单元测试
```

依赖公共 PyPI 包 `linkerbot-hand>=2.0.0,<3`（MIT）。
