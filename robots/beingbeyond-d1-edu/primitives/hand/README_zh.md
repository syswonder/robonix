# BeingBeyond D1 EDU 灵巧手原语

_[English](./README.md)_

`robonix.primitive.beingbeyond.d1_edu.hand` — BeingBeyond **D1 EDU** 六轴灵巧手的 Robonix 原语。使用 Robonix 源码树的**标准 hand 接口**，另加关节状态和触觉读取两个包内扩展约定。直接对接 DexHand SDK 的 CAN 链路，**不依赖 ROS 后端**。

## 能力

| 约定                                                    | 传输 | 作用                                                            |
| ------------------------------------------------------- | ---- | --------------------------------------------------------------- |
| `robonix/primitive/hand/driver`                         | gRPC | 生命周期（`CMD_INIT` / `ACTIVATE` / `DEACTIVATE` / `SHUTDOWN`） |
| `robonix/primitive/hand/info`                           | gRPC | 轴名与元数据                                                    |
| `robonix/primitive/hand/move_joint`                     | gRPC | 轴级位置控制，归一化 `[0, 1]`                                   |
| `robonix/primitive/hand/set_joint_speed_limits`         | gRPC | 各轴速度上限，归一化 `[0, 1]`                                   |
| `robonix/primitive/hand/set_joint_torque_limits`        | gRPC | 各轴力矩上限，归一化 `[0, 1]`                                   |
| `robonix/primitive/beingbeyond/d1_edu/hand/get_state`   | gRPC | 读当前各轴位置（包内 IDL）                                      |
| `robonix/primitive/beingbeyond/d1_edu/hand/get_tactile` | gRPC | 五指 40 单元触觉矩阵（包内 IDL）                                |

六轴为 `thumb_cmc_pitch`、`thumb_cmc_yaw`、`index_mcp_pitch`、`middle_mcp_pitch`、`ring_mcp_pitch`、`pinky_mcp_pitch`。位置、速度和力矩限制都是**归一化 `[0, 1]`**，不是弧度或牛顿。`get_tactile` 返回 SDK 原始矩阵（缺失单元为 `-1`）；读数不是牛顿力值，一次接触读数也不能证明抓取成功。

## 部署

在机器人部署清单里用 `path` 引用本包：

```yaml
primitive:
  - name: d1_hand
    path: ${ROBONIX_SOURCE_PATH}/robots/beingbeyond-d1-edu/primitives/hand
    config:
      hand_type: right
      can_iface: can0
```

`ROBONIX_SOURCE_PATH` 是机器人上的 Robonix 源码根目录。`config` 下的键是每台机器人的设置；每个键及其默认值见 `config.spec`。

## 配置

字段、单位、默认值和失败条件见 `config.spec`。要点：

- `hand_type`（`right` | `left`，默认 `right`）— 选择 DexHand SDK 内部的轴符号/映射。
- `can_iface`（默认 `can0`）— 手接的 CAN 接口。
- `bring_can_up`（默认 `false`）— 为 true 时，init 会把 DOWN 的接口按 `baudrate` 拉起（需要时先 `modprobe` `can_driver`）。非 root 部署需要 root、`sudo -n`，或为 `ip link set … type can …` / `ip link set … up` / `modprobe <驱动>` 配置免密 sudo 规则。
- `baudrate`（默认 `1000000`）— 须与手控制器固件一致。
- `tactile_timeout_s` / `tactile_max_age_s` — `get_tactile` 的新鲜度参数（共享锁等待与数据最大年龄；`ok` / `complete` / `fresh` 要分别检查）。

每个字段还可回退到对应的 `D1_HAND_*` 环境变量。

## 依赖与权限

- aarch64 Linux 主机，Python 3.10，`uv` 在 `PATH` 上，并已安装 Robonix、注册本源码树（`rbnx setup`）。SDK 只提供 cp310 aarch64 wheel，换到其他主机上构建会直接报错。
- BeingBeyond D1 EDU SDK。`scripts/fetch_sdk.sh` 从 [BeingBeyond/Beingbeyond_D1_edu_nx](https://github.com/BeingBeyond/Beingbeyond_D1_edu_nx) 下载 SDK wheel（0.2.0 版，MIT 许可）及其依赖锁文件，固定到提交 `e6e75b6`，并用 SHA-256 校验。下载直连 GitHub，认通用的 `HTTPS_PROXY` 环境变量。文件缓存在 `~/.cache/robonix/assets`，之后的构建会复用。
- CAN 权限：见上文 `bring_can_up`；非 root 运行时须预先配置接口或安装免密 sudo 规则。
- `scripts/build.sh` 用 `python3.10` 创建环境；可用 `D1_HAND_PYTHON` 指定另一个 3.10 解释器。

`scripts/build.sh` 在 `rbnx-build/venv` 下创建环境，安装 SDK 的锁文件、SDK、`robonix-api` 和 `requirements.txt`；不需要手工安装任何东西。

## 构建与运行

```bash
bash scripts/build.sh      # 下载 SDK、创建 rbnx-build/venv、安装依赖、生成绑定、编译和导入检查
bash scripts/start.sh      # 需要运行中的 Atlas；通常由部署清单经 rbnx boot 启动
rbnx caps -v | grep d1_edu # 确认 7 项能力已注册、提供方为 ACTIVE
```

`on_shutdown` 停止手部输出。除此之外没有需要清理的资源，因此不提供 `scripts/stop.sh`。

## 安全

- 命令在下发前先校验：非有限值、超出归一化 `[0, 1]` 的值或未知轴名都会**拒绝而不动作**（从不钳位或截断）。
- 先做只读检查（`info` / `get_state`），再下发 `move_joint`。
- 第一次闭手前先用 `set_joint_torque_limits` 调低上限，避免夹伤手指或损坏手。
- 命令下发不等于到位；触觉接触不等于抓牢。信任一次读数前，分别核对 `ok` / `complete` / `fresh`。

## 目录结构

```text
package_manifest.yaml   config.spec   requirements.txt
README.md   README_zh.md
scripts/{build.sh, start.sh, fetch_sdk.sh}
d1_hand/{__init__.py, main.py}
capabilities/{primitive/hand/*.toml, lib/hand/{srv/*.srv, msg/TactileMatrix.msg}}
```

## 许可证

MulanPSL-2.0
