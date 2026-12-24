# BeingBeyond D1 EDU 头臂原语

_[English](./README.md)_

`robonix.primitive.beingbeyond.d1_edu.arm` — BeingBeyond **D1 EDU** 头臂的 Robonix 原语：头部偏航和俯仰两个关节，加上同一条串行链路上的六轴机械臂。直接调用 `beingbeyond_d1_edu_sdk`，**不依赖 ROS 后端**。笛卡尔位姿由 SDK 的本地逆解求解，再用正运动学复核；没有碰撞规划。

## 能力

本包自己定义接口：能力约定和接口文件在 `capabilities/` 下（`robonix/primitive/beingbeyond/d1_edu/arm/*`），不在标准的 `arm` 族里，因为 EDU 的头和臂共用一条串行链路。

| 约定                     | 传输 | 作用                                                   |
| ------------------------ | ---- | ------------------------------------------------------ |
| `.../arm/info`           | gRPC | 本提供方的关节名、数量和型号标签                       |
| `.../arm/get_state`      | gRPC | 读取六个机械臂关节的位置和速度                         |
| `.../arm/move_joint`     | gRPC | 绝对关节位置指令（弧度）                               |
| `.../arm/move_pose`      | gRPC | 末端位姿（link0 坐标系，米和弧度），逆解加正运动学复核 |
| `.../arm/get_head_state` | gRPC | 读取头部偏航和俯仰                                     |
| `.../arm/set_head`       | gRPC | 头部偏航和俯仰指令，阻塞到稳定或超时                   |

生命周期的 `driver` 约定由框架共享的 `robonix/lifecycle/driver` 提供，本清单不声明它。

## 部署

在机器人部署清单里用 `path` 引用本包：

```yaml
primitive:
  - name: d1_arm
    path: ${ROBONIX_SOURCE_PATH}/robots/beingbeyond-d1-edu/primitives/head_arm
    config:
      dev: /dev/ttyUSB0
```

`ROBONIX_SOURCE_PATH` 是机器人上的主仓源码根目录。`config` 下是每台机器人自己的参数，全部字段和默认值见 `config.spec`。

## 配置

字段、单位、默认值和失败条件见 `config.spec`。要点：

- `dev`（默认 `/dev/ttyUSB0`）— 头臂链路的串口设备；建议用稳定的 `/dev/serial/by-id/...` 路径。
- `baudrate`（默认 `1000000`）— 必须和控制器固件一致。
- `urdf_path`（默认留空，用已安装的 EDU SDK 自带的 URDF）— 用于关节限位和逆解、正解。
- `default_vel_rad` / `default_acc_rad`（rad/s，rad/s²）— 流式指令使用的运动速度和加速度；`activate_vel_rad` / `activate_acc_rad` 只用于启动时那一次激活动作。
- `ik_pos_tol` / `ik_rot_tol`、`pos_tol_deg` / `vel_tol_deg_s`、`wait_timeout_s`— 正运动学复核和到位、稳定判断用的容差。

## 依赖与权限

- 运行 Linux 的 aarch64 主机，带 Python 3.10，`uv` 在 `PATH` 上，Robonix 已安装并登记了本仓库（`rbnx setup`）。SDK 只有 cp310 的 aarch64 wheel，其他主机上构建会直接报错。
- BeingBeyond D1 EDU SDK。`scripts/fetch_sdk.sh` 从 [BeingBeyond/Beingbeyond_D1_edu_nx](https://github.com/BeingBeyond/Beingbeyond_D1_edu_nx) 下载 SDK 的 wheel（版本 0.2.0，MIT 许可）和它的依赖锁文件，固定在提交 `e6e75b6`，并逐个做 SHA-256 校验。下载直接访问 GitHub，并遵循通用的 `HTTPS_PROXY` 环境变量。文件缓存在 `~/.cache/robonix/assets` 下，之后的构建会复用。
- 串口权限：运行用户需能访问 `dev`（例如加入 `dialout` 组，或配置 udev 规则）。
- `scripts/build.sh` 用 `python3.10` 创建环境；需要换解释器时设置 `D1_ARM_PYTHON`，指向另一个 3.10 解释器。

`scripts/build.sh` 在 `rbnx-build/venv` 下创建环境，并安装 SDK 的锁文件、SDK、`robonix-api` 和 `requirements.txt`，不需要手工安装任何东西。

## 构建与运行

```bash
bash scripts/build.sh      # 下载 SDK、创建 rbnx-build/venv、安装依赖、生成接口代码、编译和导入检查
bash scripts/start.sh      # 需要有运行中的 Atlas；通常由部署清单经 rbnx boot 启动
rbnx caps -v | grep d1_edu # 确认 6 个能力已注册、提供方为 ACTIVE
```

`CMD_ACTIVATE` 会执行一次缓慢的激活动作（机械臂到 `[0, -60, 60, 0, 0, 0]` 度，头部保持不动）。关闭由 Driver 的 `CMD_SHUTDOWN` 处理：`on_shutdown` 执行 SDK 的回零序列，然后关闭机器人，释放力矩和串口。除此之外没有需要清理的资源，因此不提供 `scripts/stop.sh`。

## 安全

- **逆解收敛检查**：只有当 SDK 的逆解收敛，并且正运动学复核的位置误差不超过 `ik_pos_tol`（默认 0.01 米）、姿态误差不超过 `ik_rot_tol`（默认 0.1 弧度）时，`move_pose` 才会下发指令。否则返回 `ok=false` 并带上测得的误差，**什么都不会发送**。返回的 `position_error` 是被接受解的正运动学残差，不是实测的到位误差。
- `move_*` 调用成功只表示指令**已发送**，不代表机械臂已经到位；需要确认时用 `get_state` 对照容差检查。
- 目标在下发前会按 URDF 的关节限位校验，超限则拒绝（从不截断）；非有限值会被拒绝。
- 先做只读检查（`info` / `get_state`），再下发运动指令。
- 没有碰撞规划、桌面间隙检查或软件急停；让操作者的手留在真实的停止装置上。

## 目录结构

```text
package_manifest.yaml   config.spec   requirements.txt
README.md   README_zh.md
scripts/{build.sh, start.sh, fetch_sdk.sh}
d1_arm/{__init__.py, main.py}
capabilities/{primitive/arm/*.toml, lib/d1_edu_arm/srv/*.srv}
```

## 许可证

MulanPSL-2.0
