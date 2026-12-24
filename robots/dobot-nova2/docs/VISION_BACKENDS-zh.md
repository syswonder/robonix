# 切换视觉后端与更换 YOLO 模型

pick 只调用 object_detect_for_arm → grasp_planning → arm_manipulation，不感知相机型号、零件类别或模型格式。后端选择属于检测服务；类别别名、权重和 ROI 属于本体部署。所有距离/位姿规则、夹爪偏角和标定仍在原工位/抓取配置中。

## 配置位置

编辑 `robonix_manifest.yaml → service → name: object_detect_for_arm → config`。修改后重启本体；不需要修改 pick 或三个服务的绑定关系。

### YOLO

```yaml
backend: yolo
yolo_model_path: models/yolo/fasteners/best.onnx
yolo_imgsz: 768
yolo_iou: 0.45
yolo_roi_px: []
min_confidence: 0.5
selection: rightmost
yolo_class_aliases_json: '{"橙色螺头":"orange_head","橙色螺栓":"orange_bolt","黄色螺栓":"yellow_bolt"}'
```

ROI 是原图 `[x0,y0,x1,y1]` 像素，空列表处理全图。开启 ROI 后，服务自动还原预测坐标到原图，再传给标定/规划。`yolo_imgsz` 必须匹配模型允许的尺寸；固定形状 ONNX 不一致会报错。权重需要有 Ultralytics OBB 元数据且导出时不内置 NMS。

同一类别有两个目标时，`selection: unique` 会拒绝歧义；本示例 `rightmost` 选择图像右侧那个，不是机械臂坐标X最大。也可配置 leftmost/largest/highest_confidence。这只是检测策略，不会绕过标定区域或运动检查。

ONNX 推理依赖：

```bash
uv pip install --python rbnx-boot/cache/object_detect_for_arm/rbnx-build/venv/bin/python \
  -r rbnx-boot/cache/object_detect_for_arm/requirements-yolo-onnx.txt
```

`.pt` 等模型使用同目录 `requirements-yolo.txt`，包含 Ultralytics/PyTorch；CPU ONNX 推理不需要训练用 CUDA 环境。

### VLM

```yaml
backend: vlm
min_confidence: 0.5
selection: unique
```

保留 `.env` 的 VLM_BASE_URL/VLM_API_KEY/VLM_MODEL。YOLO 字段可保留，VLM 不会使用 ROI、权重或类别别名。VLM 提示词和曲面 side_pair/积木四角流程保持原行为。这里的 `.env` 同时供 Pilot 使用，因此即使检测选择 YOLO，rbnx chat 的语言模型仍需要这些配置；切成 YOLO 并不表示整个系统不再调用语言模型。

### 更换另一个 YOLO 模型

修改 `yolo_model_path`、模型对应的 `yolo_imgsz`，并按其真实类别名更新 `yolo_class_aliases_json`。再根据相机画面核对 ROI、置信度阈值、IoU、多实例 selection。普通水平框不能提供可靠短轴，OBB 模型才可沿旋转框方向规划；不要仅因为文件后缀相同就认为任意 ONNX 格式通用。

例如旧水果模型类别为 apple/orange/peach/lemon/carrot/potato，导出尺寸1024，需要设置 `yolo_imgsz: 1024`，并将中文目标名映射到这些类别。它不包含绿色积木或本次三个零件类别。

## 启动与人工测试

```bash
cd "$ROBONIX_SOURCE_PATH/robots/dobot-nova2"
rbnx shutdown
./scripts/boot.sh
# 另开终端
rbnx chat
```

示例：“抓取橙色螺头”“抓取橙色螺栓”“抓取黄色螺栓”。默认后续放置/归位仍由 pick 的 auto_place 配置决定。训练检测不自动重新定义抓取高度，原固定高度 Z 仍沿用示教配置；本次视觉适配不代表已经完成零件实机抓取验收。

本机共享服务源码与启动缓存有本地补丁，远程依赖仍是 v0.2.0。尚未发布新版本前，清空缓存会失去补丁；正式发布后应更新版本引用。仅最终部署用 ONNX 和模型说明进入本体版本控制；训练数据、日志及中间权重不进入 Git，训练过程位于 ~/nova2-obb-training。

启动本体后，可先用后端无关的只读脚本检查检测结果，不通过 Pilot 生成运动计划：

```bash
primitives/orbbec_camera/rbnx-build/venv/bin/python scripts/check_vision.py 橙色螺头
primitives/orbbec_camera/rbnx-build/venv/bin/python scripts/check_vision.py 橙色螺栓
primitives/orbbec_camera/rbnx-build/venv/bin/python scripts/check_vision.py 黄色螺栓
```

脚本只调用 `object_detect_for_arm/detect`，不会调用机械臂/夹爪原语或 pick。返回的 detection 包含选择后的一个实例；`observation` 用于后续规划。想换选另一个实例可修改 selection；相同描述下选择规则不由模型随机决定。
