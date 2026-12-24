// SPDX-License-Identifier: MulanPSL-2.0
#pragma once
#include <slam_toolbox/slam_toolbox_async.hpp>
#include "motion_gate.h"
#include <memory>
#include <algorithm>
#include <std_msgs/msg/int64_multi_array.hpp>

namespace mapping_slam {
// The upstream outer filter discards pure turns before Karto can check yaw.
// Keep the asynchronous mapping backend, including its graph restore services.
class MappingNode : public slam_toolbox::AsynchronousSlamToolbox {
 public:
  using AsynchronousSlamToolbox::AsynchronousSlamToolbox;

  void configure() override {
    AsynchronousSlamToolbox::configure();
    progress_ = create_publisher<Progress>("/slam_toolbox/mapping_progress", rclcpp::SensorDataQoS());
    gate_ = std::make_unique<MotionGate>(AdmissionPolicy{
        get_parameter("minimum_travel_distance").as_double(),
        get_parameter("minimum_travel_heading").as_double(),
        minimum_time_interval_.nanoseconds(), throttle_scans_});
  }

  // Drain upstream workers while the node and Karto sensor registry are alive.
  // Call only after ROS shutdown. The base destructor joins remaining threads.
  void joinAfterShutdown() {
    for (auto &thread : threads_) if (thread->joinable()) thread->join();
    threads_.clear();
  }

 protected:
  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override {
    {
      boost::mutex::scoped_lock map_lock(smapper_mutex_);
      boost::mutex::scoped_lock tf_lock(map_to_odom_mutex_);
      scan_header = scan->header;
    }
    karto::Pose2 pose;
    if (!pose_helper_->getOdomPose(pose, scan->header.stamp)) {
      RCLCPP_WARN(get_logger(), "No odometry transform for mapping scan");
      return;
    }
    auto *laser = getLaser(scan);
    if (!laser) {
      RCLCPP_WARN(get_logger(), "Unknown mapping laser %s", scan->header.frame_id.c_str());
      return;
    }
    const MotionSample sample{rclcpp::Time(scan->header.stamp).nanoseconds(),
        pose.GetX(), pose.GetY(), pose.GetHeading()};
    const bool paused = isPaused(toolbox_types::NEW_MEASUREMENTS);
    bool below_motion = false;
    if (gate_->admit(sample, first_measurement_, paused, &below_motion)) {
      first_measurement_ = false;
      last_match_ = addScan(laser, scan, pose) ? sample.nanoseconds : 0;
    } else if (!below_motion) {
      return;  // Throttling, invalid poses and warm-up do not prove stationarity.
    }
    // Report scan time and the last successful addScan time (ns). Unequal
    // positive stamps mean a valid scan passed all checks except motion.
    Progress msg;
    const bool usable = !paused && std::any_of(scan->ranges.begin(), scan->ranges.end(),
        [&](float r) { return std::isfinite(r) && r >= scan->range_min && r <= scan->range_max; });
    msg.data = {sample.nanoseconds, usable ? last_match_ : 0};
    progress_->publish(msg);
  }

 private:
  using Progress = std_msgs::msg::Int64MultiArray;
  rclcpp::Publisher<Progress>::SharedPtr progress_;
  int64_t last_match_ = 0;
  std::unique_ptr<MotionGate> gate_;
};
}  // namespace mapping_slam
