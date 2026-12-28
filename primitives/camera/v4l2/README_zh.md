# V4L2 相机原语

_[English](./README.md)_

`robonix.primitive.v4l2` — 面向 Linux V4L2 视频设备的 Robonix 相机原语。它通过标准相机约定返回彩色 JPEG 快照，支持两类相机：单目相机，或左右拼接输出、只取一只眼的双目相机。基于 OpenCV，**不依赖 ROS 后端**，无深度、无内参。

## 能力

| 约定                                | 传输 | 作用                                                       |
| ----------------------------------- | ---- | ---------------------------------------------------------- |
| `robonix/primitive/camera/snapshot` | gRPC | 返回一帧新鲜的图像，`sensor_msgs/Image`，`encoding="jpeg"` |

## 相机模式

- **单目**（`stereo: false`）：普通单镜头 USB 相机。按配置的 `width` 打开设备，整幅画面原样返回。
- **双目**（`stereo: true`，默认）：两眼左右拼接在一幅画面里输出的双目相机。按两倍 `width` 打开设备，由 `eye` 选择左半或右半。

后台线程连续取帧，`snapshot` 返回最新的一帧。header 时间戳是主机收到帧的时间，**不是**硬件曝光时间。`frame_id` 来自配置，必须是机器人 URDF 里的坐标系。`left` / `right` 对应哪一侧物理眼须在实台上核实。

## 部署

单目相机：

```yaml
primitive:
  - name: usb_camera
    path: ${ROBONIX_SOURCE_PATH}/primitives/camera/v4l2
    config:
      stereo: false
      device: auto
      frame_id: camera
```

双目相机，取左眼：

```yaml
primitive:
  - name: head_camera
    path: ${ROBONIX_SOURCE_PATH}/primitives/camera/v4l2
    config:
      stereo: true
      eye: left
      frame_id: camera
```

`ROBONIX_SOURCE_PATH` 是机器人上的主仓源码根目录。`name` 是调用方使用的提供方 ID，它会覆盖代码里写的 ID。

## 配置

字段、单位、默认值和失败条件见 `config.spec`。要点：

- `device`（默认 `auto`）— `auto` 选唯一的 `/dev/v4l/by-id/*-video-index0` 设备，候选多于一个时报错；也可显式给 `/dev/videoN`。
- `stereo`（默认 `true`）— 单目相机设 `false`，左右拼接的双目相机设 `true`。
- `eye`（`left` | `right`，默认 `left`）— 取双目画面的哪一半；单目时忽略。
- `width` / `height` / `fps`（默认 640 / 480 / 30）— 返回图像的尺寸；双目相机的 `width` 是**单眼**值。
- `fourcc`（默认 `MJPG`）、`jpeg_quality`（默认 85，1–100）。
- `frame_id`（默认 `camera`）— 必须是 URDF 里的坐标系。
- `startup_timeout`（默认 5 秒）— 等不到有效帧则 init 失败。
- `max_frame_age`（默认 1 秒）— `snapshot` 拒绝过期帧。

## 依赖与权限

- Linux（带 V4L2），`uv` 在 `PATH` 上，Robonix 已安装并登记了本仓库（`rbnx setup`）。

- Python 3.10 到 3.12。`scripts/build.sh` 用 `PATH` 上的 `python3` 创建包环境；需要换解释器时设置 `CAMERA_PYTHON`。

- `opencv-python` 运行时需要的系统库。Debian 或 Ubuntu 上执行：

  ```bash
  sudo apt-get install -y libgl1 libglib2.0-0
  ```

- 运行用户需能访问 V4L2 设备（通常是 `video` 组）。

`scripts/build.sh` 在 `rbnx-build/venv` 下创建环境，并安装 `requirements.txt` 列出的全部依赖，不需要手工安装任何 Python 包。

## 构建与运行

```bash
bash scripts/build.sh        # 创建 rbnx-build/venv、安装依赖、生成接口代码、编译检查
bash scripts/start.sh        # 需要有运行中的 Atlas；通常由部署清单经 rbnx boot 启动
rbnx caps -v | grep camera   # 确认能力已注册、提供方为 ACTIVE
```

`rbnx build -p <本目录>` 可单独构建本包。

## 实台检查

- `snapshot` 返回的图像应为配置的 `width` × `height`。单目相机应看到完整画面；双目相机应只有配置的 `eye` 那一侧，不是另一只眼或整幅拼接图。
- 图像 header 带有较新的时间戳（主机收帧时间）和配置的 `frame_id`。

`on_shutdown` 释放采集设备。除此之外没有需要清理的资源，因此不提供 `scripts/stop.sh`。

## 安全

- 本包不控制任何执行器；故障模式只有采集或编码失败，会以 `snapshot` 的 gRPC 错误返回（帧过期、采集失败、JPEG 编码失败）。
- 本相机只提供彩色图像：无深度、无点云、无标定内参。没有另行标定前，不要在上面搭建度量三维管线。
- 改动眼别、裁剪或分辨率会使既有手眼标定失效；任何改动后须重新验证。

## 目录结构

```text
package_manifest.yaml   config.spec   requirements.txt
README.md   README_zh.md
scripts/{build.sh, start.sh}
v4l2_camera/{__init__.py, main.py, camera.py}
```

## 许可证

MulanPSL-2.0
