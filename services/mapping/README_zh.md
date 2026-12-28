# Robonix 地图服务

[English](README.md) · [主仓目录、依赖版本与安装命令](README.md#robonix-checkout-and-dependencies) · [测试步骤](tests/README.md)

使用 **RTAB-Map** 或 **slam_toolbox** 建图、保存地图并为机器人提供定位。 服务通过 Atlas 发现传感器，向导航、Scene 等消费者提供统一的 `robonix/service/map/*` 能力。

| 算法                          | 输入                                                 | 主要流程                                                    |
| ----------------------------- | ---------------------------------------------------- | ----------------------------------------------------------- |
| [slam_toolbox](#slam_toolbox) | 二维 LaserScan + 里程计 TF；也可使用三维雷达投影扫描 | 全局初始定位、从零/增量建图、检查点、区域重建、导航栅格编辑 |
| [RTAB-Map](#rtab-map)（默认） | 二维/三维雷达及/或 RGB-D；外部或内部里程计           | 二维/三维建图、数据库定位、人工位姿初始化                   |

三维点云输出取决于算法和输入，slam_toolbox 构建的是二维地图。 仓库还保留了早期尝试的 **DLIO**（Direct LiDAR-Inertial Odometry）和 **FAST-LIO2**： 两者都融合三维激光与 IMU 数据来估计运动并建图。它们属于历史实验选项，不在下文主要使用流程内； 当前接入不支持已保存地图定位，其中 FAST-LIO2 存在已知漂移问题。

## 将服务接入机器人

### 1. 准备传感器、TF 和存储

先部署 Robonix 和机器人传感器 primitive。`sensor_providers` 的值是 **部署条目的 provider 名称**，不是 ROS 话题。服务初始化时通过 Atlas 解析话题， 只绑定实际需要的输入。

| 配置角色         | Atlas 能力                                  | 用途                                               |
| ---------------- | ------------------------------------------- | -------------------------------------------------- |
| `lidar2d`        | `robonix/primitive/lidar/lidar`             | 原生二维 LaserScan                                 |
| `scan_converter` | `robonix/service/lidar/scan_converter/scan` | `service-pcld2lscan-rbnx` 输出的投影 LaserScan     |
| `lidar3d`        | `robonix/primitive/lidar/lidar3d`           | RTAB-Map 使用的 PointCloud2                        |
| `rgb`、`depth`   | `robonix/primitive/camera/rgb`、`…/depth`   | RGB-D 必须同时绑定两者                             |
| `odom`           | `robonix/primitive/chassis/odom`            | 外部里程计                                         |
| `imu`            | `robonix/primitive/imu/imu`                 | RTAB-Map 内部雷达 ICP 里程计使用，经 Madgwick 滤波 |

`lidar2d` 与 `scan_converter` 二选一。三维雷达接入 slam_toolbox 时，需单独部署 扫描转换服务并绑定其输出，仅配置 `lidar3d` 不够。

检查扫描时间戳上的 TF 链 `odom → base_link → sensor`。上游里程计必须提供连续运动估计 及 odom 到机身的 TF，绑定里程计话题不会自动补齐 TF。地图服务负责 `map → odom`。 `base_frame`、`odom_frame` 应与机器人和导航配置一致，`map_frame` 保持默认 `map`。 各节点使用一致的 ROS domain、网络和时钟；只有整个仿真使用 `/clock` 时才开启 `use_sim_time: true`。

地图与检查点应放在持久化目录。以下变量配置在**服务启动环境**，不属于部署 `config`：

```bash
export MAPPING_MAPS_DIR=/absolute/persistent/path/maps
export MAPPING_CHECKPOINT_DIR=/absolute/persistent/path/slam-checkpoints
```

原生默认目录为 `<package>/maps` 及同级 `slam-checkpoints`；Docker 默认使用包挂载内的 `/mapping/maps` 和 `/mapping/slam-checkpoints`。Docker 启动器会挂载显式指定的目录。 更换部署或清理包缓存前备份两类存储。

### 2. 选择运行目标

在地图服务条目中配置 `manifest:`，与 `path:`、`config:` 同级。

| 目标                | manifest                              | 环境要求                          |
| ------------------- | ------------------------------------- | --------------------------------- |
| x86_64 Docker       | `package_manifest.yaml`（默认）       | Docker；包构建 ROS 2 Humble 镜像  |
| Jetson arm64 Docker | `package_manifest.jetson-docker.yaml` | 兼容的 L4T 和容器环境             |
| Jetson arm64 原生   | `package_manifest.jetson-native.yaml` | 主机 ROS 2 Humble、算法及开发依赖 |

原生构建前先 source ROS 环境。当前构建脚本即使选择 slam_toolbox，也会检查 RTAB-Map 和 `imu_filter_madgwick`。slam_toolbox 工作流还需要 slam_toolbox、 Nav2 map server，以及按需安装的 `nav2_amcl` 或 `beluga_amcl`。 图工具需要 CMake、C++ 编译器、Eigen、Boost serialization/filesystem/system/thread 及 TBB；CMake **精确要求 slam_toolbox 2.6.10**。必须在目标架构上针对实际运行引擎的 Karto/Boost ABI 编译。安装 slam_toolbox 后，包构建会编译相关工具。 参见[原生定位实现](native/slam_localization/README.md)。

### 3. 构建、启动、验收

将下文某一种算法配置加入机器人已有的 `robonix_manifest.yaml`，保留已有 primitive 和其他服务，将示例 provider 名称、地图 ID 替换为实际值。

```bash
rbnx build -f robonix_manifest.yaml
rbnx boot -f robonix_manifest.yaml
```

机器人本地打开 `http://127.0.0.1:8091`；远程操作可在工作站执行：

```bash
ssh -N -L 8091:127.0.0.1:8091 robot-user@robot-host
```

再在工作站访问相同地址。页面默认只监听回环地址，没有认证；保留默认值，或通过带认证的 部署代理保护显式设置的 `webui_host`。`webui_port: 0` 会关闭 HTTP，包括编辑器和 HTTP API， 能力客户端仍可使用。

行驶前确认算法正确、传感器话题解析成功、位姿持续更新，实时激光与墙体吻合。 拖动平移、滚轮缩放、双击适配地图。加载/启动可能先返回再后台定位： **请求被接受、地图显示出来，都不代表机器人定位成功。** 等待流程完成，并用新鲜扫描验收后再导航。

## slam_toolbox

### 配置从零建图

```yaml
service:
  - name: mapping
    path: ${ROBONIX_SOURCE_PATH}/services/mapping
    # manifest: package_manifest.jetson-native.yaml
    config:
      algo: slam_toolbox
      base_frame: base_link
      odom_frame: odom
      sensor_providers:
        lidar2d: front_lidar       # 或替换为 scan_converter: pcld2lscan
        odom: base_chassis
      localizer: amcl
      localizer_particles: {min: 500, max: 2000}
      map_mode: mapping
      # 大地图建图建议设为 false，停稳后手动保存检查点。
      checkpoint_auto_save: true
      checkpoint_area_m2: 30
      checkpoint_min_interval_s: 25
      checkpoint_max_interval_s: 60
      checkpoint_keep: 15
```

`localizer: amcl` 支持无初始位姿的初始化，并提供粒子滤波回退；也可使用已安装的 `beluga`。 默认 `none` 需要足够准确的初始位姿供原生扫描匹配收敛。AMCL/Beluga 只辅助初始化， 交接后停止，不发布 TF，也不与活动 SLAM 引擎长期并行跟踪。

可选 `slam_toolbox_params` 同时调节建图和定位：

| 参数              | 默认值 | 含义                       |
| ----------------- | -----: | -------------------------- |
| `min_travel_m`    |    0.1 | 新增图节点的移动距离，米   |
| `min_heading_rad` |    0.1 | 新增图节点的转动角度，弧度 |
| `scan_buffer`     |     30 | 近期扫描缓冲数量           |
| `loop_search_m`   |    2.5 | 闭环搜索半径，米           |

不接受其他参数名，值必须为正数。完整校验规则见 [config.spec](config.spec)。 建图输入包含倾斜、无效 TF 和运动异常保护。`scan_height_guard_enabled: true` 额外拒收相对首帧高度变化超过 4 cm 的扫描，允许正常升降机身的部署保持关闭。 倾斜检测依赖完整上游姿态，仅有 yaw 的 TF 无法反映真实倾角。

### 建立并保存第一张地图

1. 使用 `map_mode: mapping`，不填写 `mapping_base_map_id`；也可在页面点击 **New mapping session**。这会用空图替换未保存的当前会话。
2. 低速巡检，重复经过易辨认结构，检查墙体与扫描对齐。地图服务本身不控制机器人运动。
3. 在 **Checkpoints** 检查备份成功情况；复杂路段前可点 **Save checkpoint now**。
4. 使用 **Save** 保存为新 ID，例如 `office-v1`，确认 **Maps** 列表显示成功。检查点是恢复版本，不等于正式地图条目。

### 在已保存地图上定位，包括未知起点

后续启动时改为：

```yaml
map_mode: localization
map_id: office-v1
```

也可运行时点击 **Maps → Load**。配置 AMCL/Beluga 且不提供初始位姿时， 服务将当前扫描与已保存栅格全局匹配。明确匹配可自动通过；有歧义时提供最多五个编号候选， 同时由粒子滤波辅助初始化。

1. 将机器人放在地图已覆盖、具有可辨识结构的位置，初次搜索时保持静止。
2. 出现候选时核对**位置和朝向**再选择；均不正确时使用 **Set pose estimate**，在真实位置按下并沿朝向拖动，或使用 **Relocalize** 重启定位。安全条件允许时，受控移动可帮助粒子滤波回退。
3. 等待实时扫描验证和引擎交接。选中候选不等于定位完成；控制器使用多帧扫描验证，只有验证后的引擎才发布公共地图变换。
4. 确认新鲜扫描贴合墙体后再执行任务。机器人被搬动或定位错误时使用 **Relocalize**，新一轮定位会使旧候选失效。

已保存地图定位期间，服务还会监测按时间戳对齐的新鲜扫描证据。持续不吻合或输入过期可能 撤销定位信任并触发重新定位；恢复任务前先检查状态。

这里的全局定位是在指定地图中寻找位置，不会自动跨地图挑选。重复房间/走廊可能需要人工确认。 编辑后的栅格参与初始化，但持续定位仍依赖原生图。

### 从已有地图继续建图

点击 **Maps → Continue mapping**，或使用以下启动字段：

```yaml
map_mode: mapping
mapping_base_map_id: office-v1
```

服务先验证机器人在旧图中的初始位置，再将扫描交给建图引擎。按上述流程处理候选、等待交接， 然后巡检新增区域，保存为 `office-v2`。mapping 模式仅填写 `map_id` 不会续建。 已保存基础图保持不变。

**模式切换：** 从建图切到定位，会捕获包含新增观测的完整当前图，创建私有只读快照； 切回建图时经验证后从该快照继续。运行快照不是正式地图，需 **Save** 才能作为后续部署版本保存。

### 从检查点恢复

> **大地图建图建议关闭自动保存**（`checkpoint_auto_save: false`）。保存完整位姿图时， slam_toolbox 需要持锁，地图越大，激光匹配和位姿更新可能等待越久。 每完成一个区域，建议停稳机器人，点击 **Save checkpoint now**，确认保存成功后再继续。 若建图中断，上次成功保存后的进度可能丢失。

自动保存默认开启。在 mapping 的 config 中设置 `checkpoint_auto_save: false` 可关闭续建开始时、面积增长和定时触发的自动检查点。 仍可点击 **Save checkpoint now** 手动保存检查点，正式地图保存、历史恢复和 SLAM 保护仍然可用。主动切换到定位模式时仍会保存当前地图图谱。

默认新增已知覆盖达到 30 m² 且距上次保存完成至少 25 秒时触发检查点。在已知区域巡检时，满 60 秒 仍会保存。每个会话保留最近 15 份完整图快照，历史会话不会自动清除，需按完整图及扫描数据大小规划磁盘。

1. 打开 **Checkpoints**，选择当前会话、恢复来源会话或 **All history**，核对地图/会话及缩略图。
2. 点击 **Restore**，未保存的当前进度将被替换；首先验证文件、哈希、坐标系兼容及冷加载。
3. 检查恢复预览，将机器人放到**该检查点地图**上的已知自由区域，保持静止，再确认位置。预览阶段不显示实时位姿/扫描，也尚未启动定位。
4. 完成候选确认与实时验证，成功后从检查点开启新建图会话；源检查点不被修改。
5. 补扫并以新的地图 ID 保存正式成果。

位姿修正超过 0.5 m 或 15° 时，会话进入 `suspect`，暂停检查点，SLAM 继续运行。 `get_mode` 仍返回 `mapping`，`detail` 给出原因。核对实际位置、朝向、扫描对齐及历史地图结构。 复核时检查雷达、里程计、扫描门控、TF 和建图引擎反馈。静止时可用连续被运动门控过滤的扫描 及稳定的里程计 TF 验证，无需移动。需重新构建原生建图节点以提供 `/slam_toolbox/mapping_progress`。 确认无误后，在 WebUI 的 Mapping checkpoints 面板点击 **Confirm map and resume checkpoints** 并确认，原会话按原策略恢复检查点，无需保存重载。 此操作保留所有图约束，不会修复错误闭环。若有重影、穿墙或地图变形，恢复可信检查点。 里程计异常、非有限位姿及基准图保护仍会停止建图。 需要保留旧地图时，不要只为清除错误而直接重置。 检查点后台完成序列化、校验和原子发布；原生序列化仍持有图锁，开销随图大小增加， 不能保证拦住全部漂移，也不能替代备份。

### 更新发生变化的区域

当家具移除等变化需要淘汰旧传感器观测时，使用 **Local rebuild**。 普通续建会添加观测，也可能保留旧障碍；只需修改导航像素时使用栅格编辑。

1. 在 **Maps** 选择未附带栅格编辑的 slam_toolbox 源图，点击 **Local rebuild**。
2. 在源图预览中画矩形或闭合多边形，框住变化区域；选区时实时叠加隐藏。
3. 点击 **Prepare rebuild**，检查**清理后的工作预览**。这一步创建临时副本，不增加正式地图，也不修改源图。
4. 将机器人放到**选区外、清理预览中仍保留的已知自由区域**，勾选确认，再点 **Localize and start rebuilding**。
5. 完成候选确认，等待建图交接成功。通过遥控或导航航点进入选区补扫；区域 Explore 需另外部署 `skill-explore-rbnx`。
6. 将结果另存为新的地图，再加载检查后用于任务。准备状态是临时的，服务重启或地图上下文变化后需重新准备。

与选区相交的历史射线会在两个原生档案中失效，可能同时移除选区外的一部分观测。 重建期间保留空扫描节点维持拓扑，最终保存时再清理并验证连通性。 若保存失败，保留会话与检查点，补扫连接后重试。带活动栅格编辑的源图会被拒绝，需选择未编辑的原生图。

### 编辑导航栅格

1. 保存地图后，点击 **Maps → Edit grid**，或访问 `/editor?map_id=office-v1`。
2. 绘制障碍、自由/未知单元、直墙或矩形，检查结果；保存前可撤销/重做。
3. 保存编辑。已保存地图定位时，有效编辑栅格用于地图能力输出和 Web UI。正在进行的初始化固定使用启动时版本；需要用新版本初始化时重新加载/定位。
4. 按需从同一版本导出 PGM 与 YAML。编辑器 **Restore** 创建无覆盖的新版本，历史版本仍保留在磁盘。

编辑保持地图几何与原生图文件不变，不能修复图变形、里程计错误，也不能消除实时传感器仍看到的真实障碍。 建图期间输出仍是实时原始栅格。slam_toolbox 的导航和 Scene 应通过地图能力解析话题， 目前为 `/robonix/map/navigation_grid`；显式绑定 `/map` 会绕过编辑结果，需更新包括 Nav2 static layer 在内的覆盖配置。关闭 HTTP 后转发器仍工作。 其他后端仅支持编辑与导出，不自动应用到运行中的定位/导航。地图与 `.grid-edits` 必须一起备份。 导入、版本和大小限制见[栅格编辑参考](docs/grid-editor.md)。

## RTAB-Map

### 配置输入与部署

```yaml
service:
  - name: mapping
    path: ${ROBONIX_SOURCE_PATH}/services/mapping
    config:
      algo: rtabmap
      sensor_providers:
        lidar3d: roof_lidar
        odom: base_chassis
        # rgb: front_camera
        # depth: front_camera
      occupancy_sources: [lidar]
      deskew_lidar: true
      params_file: config/rtabmap_params.yaml
      rtabmap_params:
        Grid/FootprintLength: 0.84
        Grid/FootprintWidth: 0.60
```

构建前将[参数模板](config/rtabmap_params.template.yaml)复制到**机器人部署仓库**的 `config/rtabmap_params.yaml`，并调整为实际机身尺寸。`params_file` 相对部署清单解析， 内联 `rtabmap_params` 最后覆盖；上游模板不会自动加载。 去畸变需要 lidar3d 的逐点时间戳；二维/RGB-D 或无逐点时间的点云应删除该配置。 绑定外部里程计时使用 odom TF 去畸变。

二维雷达将 `lidar3d` 改为 `lidar2d` 或 `scan_converter`。RGB-D 同时绑定 `rgb` 和 `depth`， 根据实际输入选择 `occupancy_sources: [depth]` 或 `[lidar, depth]`。 不绑定外部里程计时由 RTAB-Map 使用内部里程计。 前文的 `localizer`、检查点、区域重建属于 slam_toolbox 流程，RTAB-Map 使用自己的数据库定位。

### 建图、保存与定位

1. 使用默认 `map_mode: mapping` 启动，每次创建新的运行数据库；巡检后以新 ID 保存。
2. 执行任务时使用 `map_mode: localization` 加 `map_id`，或点击 **Maps → Load**。服务将保存的数据库复制到私有运行路径。
3. 需要初始位姿时用 **Set pose estimate** 指定正确位置和朝向；ROS 客户端使用 `/initialpose`。随后检查实时激光对齐。RTAB-Map 不使用 slam_toolbox 的 Top-K 候选。
4. 需要另一张地图时重启到 mapping 模式，另存新 ID。已有正式地图不覆盖。

RTAB-Map 的 `load_map` 总是进入定位模式，即使请求 mapping。 从定位切回建图时，旧图组件可能暂时不出现在发布地图中，直到闭环重新连接；这不表示数据库被删除。 新图建议通过重启开始。**Reset** 会将原点重设到机器人当前位置，使旧坐标失效。 加载或重置前先 **Save** 保留有用进度。

RTAB-Map 运行数据库默认位于 `/tmp/robonix-mapping-runtime`，与 `<maps>/<id>/rtabmap.db` 分开。可选 RTAB-Map 查看器需要 X server，也支持无显示运行； 启动环境中设置 `MAPPING_ENABLE_VIZ=false` 可禁用查看器。

### 可选：拆分定位与导航里程计

需要内部 ICP 精度，同时使用低延迟底盘里程计导航时，改用以下 RTAB-Map 配置：

```yaml
algo: rtabmap
base_frame: base_link
odom_frame: odom_icp
navigation_odom_bridge: true
navigation_odom_topic: /odom
navigation_odom_frame: odom
sensor_providers:
  lidar3d: roof_lidar
```

私有里程计只发消息、不发 TF；底盘负责 `odom → base_link`，地图服务结合时间对齐轨迹 计算 `map → odom`。两个 odom frame 必须不同，且不能配置 `sensor_providers.odom`。 完整参数见 [config.spec](config.spec)。

## 程序接入与地图存储

消费者通过 Atlas 解析能力，避免硬编码 ROS/RPC 地址。通用操作包括 `save_map`、 `list_maps`、`load_map`、`pose_estimate`、`switch_mode`。 `get_pose_candidates` 仅支持 slam_toolbox，使用候选前核对响应的 `map_id`、`generation`， 丢弃旧上下文结果。空列表可能代表搜索中、验证中、成功或无需选择，不能单靠空列表判断成功。

正式地图带算法标记，拒绝跨算法加载和同 ID 覆盖。目录包含 `meta.yaml`、 `occupancy.{pgm,yaml,png}` 和算法数据：`rtabmap.db`，或 `posegraph.posegraph` 与 `posegraph.data`；三维导出取决于算法和输入。 备份完整目录，包括编辑版本与来源信息。消费者保存坐标时应跟踪地图 lifecycle 的身份和 generation， 正确处理加载、重置及新会话。

程序调用需检查响应的 `ok`、`detail`，再等待异步完成。高级会话、检查点和区域操作 属于 [Web API](src/mapping_rbnx/webui.py)，并未新增共享 RPC 合约。能力参考见 [CAPABILITY.md](CAPABILITY.md)，完整部署参数见 [config.spec](config.spec)。

## 常见问题

| 现象                    | 排查与处理                                                                                                                                  |
| ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| 无地图/无扫描叠加       | 核对 provider 名称及能力、启动解析话题日志、传感器输出、ROS domain、时钟与扫描时刻 TF；slam_toolbox 需要 LaserScan，仅有 PointCloud2 不够。 |
| 扫描被拒收或不新增节点  | 检查倾斜、完整传感器 TF、可选高度保护、里程计突跳和时间顺序；区分门控拒收和正常移动阈值。                                                   |
| 全局定位一直有歧义      | 选择具有明显结构的已知区域，核对位置和朝向，人工估计或重启定位，不要降低验证阈值强行通过。                                                  |
| 有地图但机器人未就绪    | 查看定位状态与新鲜扫描；检查点/区域预览和请求被接受不代表位姿有效。                                                                         |
| 续建却生成空图          | 使用 `mapping_base_map_id` 或 **Continue mapping**，mapping 模式单独填写 `map_id` 无效。                                                    |
| 重启/加载后看不到检查点 | 切换 **All history**，核对持久目录；当前会话列表有意排除无关会话。                                                                          |
| 建图变为 suspect        | 检查里程计、扫描对齐和图变形，恢复此前可信检查点。                                                                                          |
| 区域重建初始化被拒绝    | 在清理预览中选择选区外、仍保留的已知自由区域；使用未编辑图，过期准备需重新执行。                                                            |
| 重建结果无法保存        | 查看连通性/最终清理错误，补扫连接再重试，保留源图与检查点。                                                                                 |
| 编辑不影响导航          | 使用已保存地图定位，重新绑定能力或更新硬编码 `/map` 为导航栅格；RTAB-Map 编辑仅导出。                                                       |
| 找不到地图或算法不匹配  | 检查 `MAPPING_MAPS_DIR`、挂载、地图 ID 和算法文件；只有栅格图片不能恢复原生图。                                                             |
| RTAB-Map 切换后地图消失 | 回到熟悉结构促成闭环，或重启加载保存版本；新图使用新建图会话。                                                                              |
| 图工具编译/加载失败     | 在目标架构上使用 slam_toolbox 2.6.10 和匹配依赖重编译，不要将 x86 二进制复制到 Jetson。                                                     |

## 更多参考

- [测试说明](tests/README.md)：Python/JavaScript 测试命令与原生 CTest 入口。

- [栅格编辑](docs/grid-editor.md)：版本、导入导出及内存/请求大小限制。

- [全局定位基准](BENCHMARK.md)：数据集和离线评估。

- 代码：[地图操作](src/mapping_rbnx/map_ops.py)、[Web API](src/mapping_rbnx/webui.py)、[算法启动](launch)、[构建启动脚本](scripts)。

许可证：MulanPSL-2.0
