<!-- SPDX-License-Identifier: MulanPSL-2.0 -->

# Localization v1

`odom` publishes local odometry as `nav_msgs/msg/Odometry`. The header and child frame identify the odometry frame and robot base. `pose` publishes the localization pose and covariance as `geometry_msgs/msg/PoseWithCovarianceStamped` in the declared map frame. `status` publishes the provider's JSON status as `std_msgs/msg/String`, including data validity, readiness and map identity when available.

The provider exposes `robonix/lifecycle/driver` for lifecycle and deployment configuration. Scene selects the configured localization provider ID when applying the origin and identity of the loaded outdoor map. A ROS sample or an active lifecycle alone does not establish that localization is ready for motion.

The imported contract definitions retain the [OutdoorNav MIT notice](../../LICENSES/OutdoorNav-MIT.txt).
