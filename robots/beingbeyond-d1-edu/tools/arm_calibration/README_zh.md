# arm_calibration — D1 EDU 手眼标定工具

_[English](./README.md)_

D1 EDU 头臂与左眼相机的台面标定工具链：对棋盘格采点，拟合相机→基座单应，并用 点击悬停验证。各模块与抓取技能包内置的文件（`skills/cube_grasp/core/`）相同 （同步快照；两份要一起改）。

| 文件                   | 职责                                                                                               |
| ---------------------- | -------------------------------------------------------------------------------------------------- |
| `calibrate_handeye.py` | CLI/GUI 入口：`live`（采点）、`fit`、`project`、`validate`，另有 `check-sdk` / `check-preparation` |
| `geometry.py`          | npz 读写、单应拟合、投影、区域检查                                                                 |
| `camera.py`            | 双目相机左眼采集                                                                                   |
| `edu_arm.py`           | EDU SDK 适配：状态检查、头臂运动、会话范围、回位关闭                                               |
| `preparation.py`       | EDU 数值 IK、抬升/转腕准备路径预检                                                                 |
| `offline_pixel_map.py` | 离线像素→基座映射检查                                                                              |
| `test_click_goto.py`   | 独立的点击悬停验证                                                                                 |

## 用法

工具需要一个带 BeingBeyond D1 EDU SDK、numpy、scipy 和 opencv 的 Python 3.10 环境。头臂原语的构建环境里都有：

```bash
bash build.sh                                    # 构建所有包，含头臂原语
export D1_ARM_DEVICE=/dev/serial/by-id/...       # 头臂串口，现场核实
export D1_CAMERA_DEVICE=/dev/v4l/by-id/...       # 左眼相机设备，现场核实
PY=primitives/head_arm/rbnx-build/venv/bin/python
cd tools/arm_calibration
$PY -B calibrate_handeye.py live                 # 采点（操作员 GUI）
$PY -B calibrate_handeye.py fit <samples.json>   # 拟合并保存新 npz
```

设备路径从 `D1_ARM_DEVICE` / `D1_CAMERA_DEVICE` 读取；命令行的 `--device` 和 `--camera` 可以覆盖，两处都没给时 live 会拒绝启动。`test_click_goto.py` 用同样的 默认值。

`live` 以 Example 2 姿态起步，I/K/J/L 单键转头（每次 2°），锁定视角后空格采点； `C` 拟合并保存带时间戳的新 npz（不覆盖旧文件）。会话范围、容差与安全注意事项见 工作区文档；本工具**可运动**，运动命令须现场授权并有安全措施。

## 产出与去向

`fit` 生成 `handeye_calib.<时间戳>.npz` 及配套原始采点文件和 `*.head.json`。 已部署的抓取技能**不**读取本目录：它加载技能包 `skills/cube_grasp/models/` 内随包的标定，并按指纹核对对准偏移与手型记录。重新标定后，按技能包 `models/README.md` 更新（替换 npz + head.json，并在本机重录两个 json 记录）—— 三个文件指纹绑定。

拟合平面就是采点所在表面；单应只对该平面成立。重新安装相机或改变桌面后标定失效。

## 许可证

MulanPSL-2.0
