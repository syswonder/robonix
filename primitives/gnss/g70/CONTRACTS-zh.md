# GNSS 能力约定 v1

定位、状态和地速来自 Robonix 中央契约。 默认使用框架的共享生命周期 `robonix/lifecycle/driver`。

| 约定                                | mode / transport | 类型                           | 固定端点        |
| ----------------------------------- | ---------------- | ------------------------------ | --------------- |
| `robonix/primitive/gnss/fix`        | topic_out / ros2 | sensor_msgs/msg/NavSatFix      | /gps/fix        |
| `robonix/primitive/gnss/rtk_status` | topic_out / ros2 | gnss/msg/GnssStatus            | /gps/rtk_status |
| `robonix/primitive/gnss/velocity`   | topic_out / ros2 | geometry_msgs/msg/TwistStamped | /gps/velocity   |

## fix

直接绑定现有驱动发布的话题，不复制或改写消息。位置为 GNSS 天线的 WGS 84 经纬度，高程为椭球高，单位米；保留原始 header、status、协方差及其类型。 不是 base_link 位姿，不包含航向、杆臂补偿、地图 datum 或 ENU 转换。 G70 驱动会将 GGA 海拔高与大地水准面差相加得到椭球高。 NavSatFix.status 不能单独区分 RTK FIX 与 FLOAT，须结合 RTK 状态。

## RTK 状态

Robonix 的 `gnss/msg/GnssStatus` 用 `state` 表示固定解、浮点解、失锁等状态。`fix_stamp` 和 `velocity_stamp` 对应实际发布的样本。`solution_epoch_ms` 来自接收机时间，并处理 UTC 跨日和 GPS 周翻转。只有位置和地速来自同一测量历元时，`velocity_matches_fix` 才为真。

有效的 UBX NAV-PVT 解提供接收机测速精度 `speed_accuracy_mps`。RMC 无测速精度时填 NaN。失锁后继续发布位置和状态，分别标为无解和失锁。消费者应同时检查关联标志、样本龄期和精度。

G70 与消费者必须用同一份 Robonix 中央消息定义构建。外部驱动模式至少需要发布位置和标准状态。启用 `require_velocity` 时还需要发布有效地速。

## 接收机地速与位置协方差

中央 `robonix/primitive/gnss/velocity` 使用 ROS 2 `geometry_msgs/TwistStamped`，端点 `/gps/velocity`。 frame `gnss_enu`，linear.x=东速、linear.y=北速（m/s）。来源为校验后的 RMC 地速和真航迹，或 UBX NAV-PVT 的水平地速。 RMC 相同 UTC 的重复数据沿用原测量时间。 同 UTC 的 GST 提供 latitude/longitude/altitude sigma（m），转换为 NavSatFix 对角协方差；保留对应 GGA 的原 header，不把 GST 后到当成新定位。没有有效 GST 时仍标 UNKNOWN，不从 HDOP 猜精度。
