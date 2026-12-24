# robonix.service.grasp_planning

从检测结果生成抓取候选与放置路线。平面垂抓、定姿、方向接近、RGB-D 表面/支撑平面和指定手型共用有序阶段。服务不操作硬件。

## 依赖与配置

输入来自 [object_detect_for_arm](https://github.com/syswonder/service-object-detect-for-arm-rbnx) 的 detect_object，由调用方转交，不自行重新拍照。ToolDescriptor 由调用方从末端信息和部署配置构造。配置文件由本体提供，不依赖机械臂 SDK、IK 或 ROS 节点。

与 pick 共用部署的 profiles_path 和 workcell_path。每套方案中的 `execution` 由 pick 负责，规划服务不执行使能、放置或回位。命名位的示教关节角由运动服务读取，候选规划无需准备位的笛卡尔坐标。新 profile 可使用 tool_axis_offset_deg、tool_alignment_confirmed、tool_timeout_s，兼容 jaw_axis_offset_deg、jaw_alignment_confirmed、gripper_timeout_s。每组只填写一种命名。标定文件随工位版本固定，更换后重启整套部署。

组件版本 `0.3.0`。在机器人部署的 `service` 中配置实例名、来源和 [config](config.example.yaml)。字段说明见 [config.spec](config.spec)。相对路径从本体根目录解析；独立运行时设置 `ROBONIX_PICK_CONFIG_ROOT`。不把标定、工位、设备地址或密钥放入共享包。

```yaml
- name: grasp_planning
  url: https://github.com/syswonder/service-grasp-planning-rbnx
  branch: main
  # config: 参见 config.example.yaml
```

## 构建与调用

安装 Robonix CLI、uv 和 Python 3.11，在仓库根目录运行：

```bash
rbnx validate .
bash scripts/build.sh
```

构建只使用本包文件和已安装的 Robonix SDK。由本体的 `rbnx boot` 管理生命周期。接口见 [CAPABILITY.md](CAPABILITY.md)，机器可读定义见 [capabilities](capabilities)。

grasp_request 接收 observation、detection、profile_id、tool。拒绝错帧、过期、超宽、工具不符的候选。phases 是受限序列，含工具动作和标有 path、速度比例、attached 的运动段。plan_place 按命名地点、显式位姿或视觉观测规划释放及可选撤离。方向使用基座系，姿态用 xyzw，距离用米。
