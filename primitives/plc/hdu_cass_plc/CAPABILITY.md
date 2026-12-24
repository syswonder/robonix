---
description: CASS / CODESYS 控制柜的关节与笛卡尔运动控制：读取实测位姿、上电使能、回零、按 ACS 或 MCS 目标运动，MCS 目标的工作空间越界在发帧前拒绝。
---

# PLC 控制柜原语

控制柜通过自定义 AA55 二进制 TCP 帧驱动（单连接、逐帧同步：发一帧 → 等同一
SEQ 的 ACK → 才发下一帧）。**ACK 在动作完成之后才发**，所以 `move` / `home`
是阻塞调用，返回时轴组已到位。

本原语只描述控制柜**暴露什么能力**，不假定本体形状：关节数来自清单
`config.dof`，关节名按 `J1..J<dof>` 自动生成；MCS 的维度固定为 6，与本体无关。
换本体只改配置、不改代码。

## 传输

五条契约的 `mode` 都是 `rpc`（一次请求、一次响应）。同一份契约可以挂不同
传输，本原语声明如下：

| 契约 | gRPC | MCP |
|---|:---:|:---:|
| `get_state` | ✅ | ✅ |
| `move` | ✅ | ✅ |
| `home` | ✅ | ✅ |
| `power_on` | — | ✅ |
| `power_off` | — | ✅ |

MCP 的 tool 名是契约 ID 的末段（`get_state` / `move` / `home` / `power_on` /
`power_off`），由框架从契约 ID 推出，不可改写。模型侧（Pilot → Executor）只
看得到 MCP 能力；确定性客户端走 gRPC。**`power_on` / `power_off` 只有 MCP**，
用 gRPC 调会找不到提供方。

传输不改变语义：两种传输背后是同一份实现，返回字段也来自同一份 `.srv`。

## 调用顺序

真实设备上第一次动作必须是这个顺序，少一步就会被 PLC 回 `plc_status=4`：

```text
power_on  →  home  →  move(目标)  →  …  →  power_off
```

- `power_on`：伺服使能。**⚠ 抱闸在此刻松开，垂直轴可能下沉。** ACK 要等 PLC
  内部 `powerDone`，最长 20 s，不是秒回。
- `home`：**轴组回零**，阻塞到 PLC 回 ACK。回零目标由 PLC 固件常量
  `ARM1_tsHomePos` 决定（`workcell.yaml` 只含 `tcp` / `workspace` 两节）。
  回零前请确保已 `power_on`；未使能时 PLC 会回 `plc_status=4`。
- `move`：阻塞到到位。走到目标后会丢掉「已回零」的推断（见下）。
- `power_off`：伺服下电。**⚠ 不是急停**，失能后垂直轴可能下坠。

`get_state` 是只读的，任何时刻都可以调；未使能时 PLC 回 `plc_status=4`，这
是设备明确回答「没使能」，**链路是好的**。

## 坐标系

| `coord_system` | 含义 | `position` 长度 |
|---|---|---|
| `0` = ACS | 关节角，单位**度**，个数 = 清单 `config.dof` | 必须 `dof` |
| `1` = MCS | x,y,z **mm** + rx,ry,rz **度**，基座系，欧拉 XYZ（`R = Rz·Ry·Rx`） | 3 或 6 |

MCS 只给 3 个（x,y,z）时，姿态的 rx,ry,rz **按 0 补齐**。注意这与「沿用当前
姿态」不同：要保留当前姿态，请先 `get_state` 再原样回填后三位。

线上的协议载荷恒为 **6 维**（PLC 固件按 6 个 int32 解析，ACS 与 MCS 都一样，
这是现有协议的缺陷）：ACS 的 `dof` 个关节、MCS 的 3 个平移都在发帧前补 0 到 6。
`get_state` 的返回同样按逻辑维数截断：ACS 返回 `dof` 个，MCS 返回 6 个。

**不做单位换算**：填错单位不会报错，只会走错地方。

## 工作空间

`move` 在校验参数后、发帧前判一次笛卡尔工作空间（部署仓库 `config/workcell.yaml`
的 `workspace` 小节）：

- 闭区间 `[min, max]`，等于边界算合规；`null` = 该轴不限。
- **只判 MCS 目标**。本层不做运动学换算——正解、逆解都在 PLC 里——所以 ACS
  （关节角）目标原样下发，由 PLC 的关节限位判定。
- 越界返回 `transport_error=12`、`plc_status=-1`、`elapsed_s=0`，轴组不动，
  越限的轴写进 `limit_detail`（如 `z=-260.000 不在 [-200.000, 1270.000]`）。
- MCS 只给 3 个分量时，姿态那 3 个轴不参与判定。

框的具体数值写在部署仓库的 `config/workcell.yaml` 里；本原语不提供静态描述
契约，`move` 被拒时会把越限的轴和区间写进 `limit_detail`。

## 状态字段

`get_state` 的 `powered` / `homed` 是**推断值**，不是 PLC 上报的（协议里没有
这两个量）：

- `powered`：`power_on` 成功后为 true；`power_off` 成功、链路级失败、PLC 回
  `status=4`（任何命令）时归零。
- `homed`：`home` 成功后为 true；`move` 成功、重新使能、`power_off` 成功、
  断链、PLC 回 `status=4` 时归零。进程重启后全部归零——它保证的是「本进程
  知道的事」，不是设备的历史。

要确认「现在能不能动」，用 `get_state` 的 `valid` + `plc_status`，不要只看
`powered`。

## 错误判读

两个维度不能混：

- `transport_ok=false` → 话没送到。`transport_error` 说明原因（见下），
  此时 `plc_status` 恒为 `-1`。
- `transport_ok=true` 且 `plc_status≠0` → PLC 收到了但拒绝。

| `transport_error` | 含义 | 该查哪里 |
|---|---|---|
| 1 | 建连失败 / 通道已失效 | 控制柜断电、IP、白名单、需断电复位 PLC |
| 2 | 发送失败 | 连接被对端断开 |
| 3 | 等 ACK 超时 | 动作时间超过估算值 |
| 4 | 应答格式错 | 固件与协议版本不一致 |
| 5 | 排队超时（忙） | 同一台控制柜上并发太多命令 |
| 6 | 目标不在白名单 | `workcell.yaml` 的 `tcp.allowed_hosts` |
| 7 | 参数非法（**未发帧**） | 长度不对、坐标系越界、NaN、全零目标 |
| 11 | 语义层未初始化 | `on_init` 失败 |
| 12 | **超出工作空间**（未发帧） | `workcell.yaml` 的 `workspace`；细节看 `limit_detail` |

| `plc_status` | 含义 |
|---|---|
| 0 | OK |
| 1 | 参数非法（TYPE/SYS 不符、LEN 太短） |
| 2 | 运动出错（`plc_err` 是运动块的 `ErrorID`） |
| 3 | 未知命令 |
| 4 | 未使能 / 未就绪（`power_on` 之前的一切动作都会回它） |
| 5 | PLC 内部等超时（等上电 20 s、等运动 120 s） |

`plc_status=2` 是「链路好、设备明确报错」；`plc_status=4` 通常只是还没上电。

## 已知限制

1. **没有 STOP**。协议里没有停止命令码，`move` 下发后软件侧无法中止。
   急停必须走独立硬回路；`power_off` 是失能，不是急停。
2. **没有速度参数**。速度由 PLC 侧常量决定，改不了。
3. **PLC 单连接**。同一时刻只服务一条命令，并发请求在进程内排队
   （`queue_timeout_s`）。断开必须走 `0x0A` 握手；超时或裸断之后 PLC 可能停在
   旧会话上，表现为「连得上、永远不回帧」，只能断电复位。
4. **关节行程不在这里判**。越界由 PLC 回 `plc_status=2`；本地只判 MCS 目标的
   笛卡尔工作空间。
5. **全零目标默认拒绝**。agent 构造的空请求天然全零，放行等于「一句话让轴组冲
   回零位」。真要回零请用 `home`。
