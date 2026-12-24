# Nova2 抓取栈 0.3.0

## 部署

本体的 `robonix_manifest.yaml` 通过 `${ROBONIX_SOURCE_PATH}` 引用主仓的机械臂操作、抓取规划和 pick 包。检测服务仍通过 URL 获取，由 `rbnx build` 放入 `rbnx-boot/cache/object_detect_for_arm`。

| Provider              | 对外契约                                                                                                                              | 传输                |
| --------------------- | ------------------------------------------------------------------------------------------------------------------------------------- | ------------------- |
| object_detect_for_arm | service/perception/object_detect/{detect_object,verify} v2                                                                            | MCP                 |
| grasp_planning        | service/perception/grasp_pose/{grasp_request,plan_place} v2                                                                           | MCP                 |
| arm_manipulation      | service/manipulation/{inspect,ensure_ready,plan_motion,move_to_pose,move_to_joints,move_to_named,status,cancel,stop} v2               | MCP                 |
| pick                  | skill/pick/{pick,place,home,status,cancel,destinations}                                                                               | MCP，动作异步       |
| nova2_arm             | primitive/arm/{info,get_state,enable,stop,solve_ik,move_pose,move_joints} 及运动 status/cancel；state、joint_states、end_pose_stamped | gRPC                |
| orbbec_camera         | primitive/camera/capture、primitive/camera/snapshot                                                                                   | MCP、gRPC           |
| tg9801_gripper        | primitive/gripper/{info,open,grip} 与 get_state、state                                                                                | MCP 命令、gRPC 反馈 |

以上 ID 均以 `robonix/` 开头。设备 IDL 分别在原语的 `capabilities/lib/{arm,camera,gripper}`。运动服务和技能的 `client/` 带有编译客户端所需的 protobuf 定义；原语 IDL 改变时同步生成并检查对应客户端。Nova2 不注册可选的 execute_trajectory；该接口用于轨迹型机械臂。服务的 IDL 由各服务的 capabilities/lib 提供，输入为具名字段。

### 标准契约一致性

[标准仓 PR #1](https://github.com/Chenyantt/robonix/pull/1) 和本体使用同一组 ID。机械臂 `get_state.state` 与 `state` 共用 ArmState，夹爪采用 GripperState，相机 capture 返回 RGBD 容器、CameraInfo 和时间误差；平面抓取只取彩色图，snapshot 只返回一帧图像。机械臂的位姿单位为米、弧度和 xyzw 四元数。动作被受理不等于到位；仅 `SUCCEEDED` 且 `CONFIRMED` 才表明已完成。

完成本体构建后可在本体目录运行以下离线检查。参数为标准仓检出路径，需事先在该标准仓运行 `cargo build --locked -p robonix-codegen`。检查覆盖 20 份契约（19 份新增与已有的 camera/snapshot）及生成的 RPC、流模式和关联消息，包含 Nova2 不注册的三份可选轨迹接口和 `contracts/hand/` 中的 `hand/get_state` 镜像。此镜像只用于一致性校验，不会将夹爪声明为灵巧手。

```bash
primitives/nova2_arm/rbnx-build/venv/bin/python scripts/check_contracts.py ../robonix-contract-pr
```

## 离线验证

更换设备先看[最小接口与配置](DEVICE_INTEGRATION-zh.md)。从本体根目录运行。已构建的工作区可从离线测试开始。新检出时用 `rbnx build -f robonix_manifest.yaml` 构建本体及组件。

```bash
primitives/nova2_arm/rbnx-build/venv/bin/python scripts/check_deployment.py
${ROBONIX_SOURCE_PATH}/services/arm_manipulation/rbnx-build/venv/bin/python tests/test_pick_stack.py
```

这组测试使用合成画面、模拟设备和 MuJoCo 运动学，不打开串口、相机或控制器，也不验证实际接触与碰撞。

## 真机验收

先确认急停可用、工作区无人、夹爪空载、控制器处于 TCP/IP 模式、User0/Tool0 与示教一致。当前部署使用本地 YOLO OBB 模型；首次构建后按[视觉配置](VISION_BACKENDS-zh.md)安装 ONNX 依赖。启动本体会连接硬件：

```bash
./scripts/boot.sh
```

在另一终端进入同一目录，先验证只读链路：

```bash
primitives/orbbec_camera/rbnx-build/venv/bin/python scripts/check_vision.py 橙色螺头
rbnx chat
```

1. “只查询机械臂状态、夹爪状态和可用放置地，不要使能或移动。”检查 tabletop、白盒子、auto_place 和默认地点。
2. 核对检测框、标定、夹爪安装角、抓取高度与白盒子位置。原生模式只检查端点，不做全路径避障。
3. 在场监护，确认 `config/manipulation/grasp_profiles.yaml` 的 `profiles.tabletop.execution` 中 `auto_place: true` 后说“抓取橙色螺头”。检查一次抓取、一次释放、一次空手回位。
4. 空载、静止、没有运行中任务时，改为 `auto_place: false`，重启本体并新开 Chat。重新摆放目标，说“抓取橙色螺头”。确认抬升后保持夹持，没有放置或回位。
5. “把当前夹持的物体放到白盒子里。”确认已释放且未回位。再说“回准备位”。空载停稳后按需要恢复配置。

## 重启与异常处理

Pick 不保存任务文件。重启后无需清理记录或恢复上次任务。末端空载时可抓取或回位，持物时可放置。若通过夹爪原语手动松开，等待停稳且反馈为空载后再回位。

`request_id` 不防止重复执行。若通信中断，先检查现场、控制器和末端反馈，不要直接重发。若确认已释放但回位失败，排除故障后单独回位。当前任务的 `completed_steps` 可辅助判断执行到了哪一步；新任务开始或重启后无法再查询上次结果。
