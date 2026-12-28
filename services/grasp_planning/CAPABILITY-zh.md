# robonix.service.grasp_planning

从检测结果生成抓取候选与放置路线。平面垂抓、定姿、方向接近、RGB-D 表面/支撑平面和指定手型共用有序阶段。服务不操作硬件。

MCP 服务契约前缀：`robonix/service/perception/grasp_pose/`，版本 2。直接传递 IDL 字段，不使用 request_json。公共结果字段 ok、error_code、message；ok 表示调用成功，不代替运动完成证据。

| 方法            | 请求和结果                                                             |
| --------------- | ---------------------------------------------------------------------- |
| `grasp_request` | [GraspRequest.srv](capabilities/lib/grasp_recipe/srv/GraspRequest.srv) |
| `plan_place`    | [PlanPlace.srv](capabilities/lib/grasp_recipe/srv/PlanPlace.srv)       |

grasp_request 接收 observation、detection、profile_id、tool。拒绝错帧、过期、超宽、工具不符的候选。phases 是受限序列，含工具动作和标有 path、速度比例、attached 的运动段。plan_place 按命名地点、显式位姿或视觉观测规划释放及可选撤离。方向使用基座系，姿态用 xyzw，距离用米。

输入来自 [object_detect_for_arm](https://github.com/syswonder/service-object-detect-for-arm-rbnx) 的 detect_object，由调用方转交，不自行重新拍照。ToolDescriptor 由调用方从末端信息和部署配置构造。配置文件由本体提供，不依赖机械臂 SDK、IK 或 ROS 节点。

兼容入口 grasp_planning/plan 仅供旧调用方读取，不用于新版技能。
