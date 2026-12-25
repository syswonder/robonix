// SPDX-License-Identifier: MulanPSL-2.0
#pragma once
#include <slam_toolbox/slam_toolbox_localization.hpp>
#include "motion_gate.h"
#include "sparse_chains.h"
#include <memory>
#include <chrono>
#include <condition_variable>
#include <thread>
#include <mutex>

namespace mapping_slam {
// Package-owned admission policy around the installed localization library.
// Matching, graph loading, ROS services and output are inherited unchanged.
class LocalizationNode : public slam_toolbox::LocalizationSlamToolbox {
 public:
  explicit LocalizationNode(rclcpp::NodeOptions options) : LocalizationSlamToolbox(options) {}

  void configure() override {
    LocalizationSlamToolbox::configure();
    // Read ROS parameters in their declared SI units. Karto's heading getter
    // returns degrees in 2.6.10, so it must not be used as a radian threshold.
    gate_ = std::make_unique<MotionGate>(AdmissionPolicy{
        get_parameter("minimum_travel_distance").as_double(),
        get_parameter("minimum_travel_heading").as_double(),
        minimum_time_interval_.nanoseconds(), throttle_scans_});
  }

  void loadPoseGraphByParams() override {
    LocalizationSlamToolbox::loadPoseGraphByParams();
    boost::mutex::scoped_lock lock(smapper_mutex_);
    saved_ = {};
    auto *mapper = smapper_->getMapper();
    auto *graph = mapper ? mapper->GetGraph() : nullptr;
    if (!graph) return;
    saved_.graph = graph;
    for (const auto &[sensor, vertices] : graph->GetVertices()) {
      if (!vertices.empty()) saved_.sensors[sensor.ToString()] = {vertices.rbegin()->first, 0};
    }
  }

  ~LocalizationNode() override { stopWorker(); }

 protected:
  // A derived class must join before destroying state used by addScan().
  void stopWorker() {
    {
      std::lock_guard<std::mutex> guard(mu_);
      stopping_ = true;
      pending_.reset();
    }
    ready_.notify_one();
    if (worker_.joinable()) worker_.join();
  }

  bool waitForScanIdle(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> guard(mu_);
    return idle_.wait_for(guard, timeout, [this]{ return !pending_ && !processing_; });
  }

  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override {
    std::lock_guard<std::mutex> guard(mu_);
    if (stopping_) return;
    const auto stamp = rclcpp::Time(scan->header.stamp).nanoseconds();
    if (stamp <= newest_) return;
    newest_ = stamp;
    pending_ = std::move(scan);
    if (!worker_.joinable()) worker_ = std::thread(&LocalizationNode::run, this);
    ready_.notify_one();
  }

 private:
  using Scan = sensor_msgs::msg::LaserScan::ConstSharedPtr;
  std::mutex mu_;
  std::condition_variable ready_;
  std::condition_variable idle_;
  bool processing_ = false;
  bool stopping_ = false;
  Scan pending_;
  int64_t newest_ = -1;
  std::thread worker_;

  void run() {
    try {
      while (true) {
        std::unique_lock<std::mutex> guard(mu_);
        ready_.wait(guard, [this]{return stopping_ || pending_;});
        if (stopping_) return;
        auto scan = std::move(pending_);
        processing_ = true;
        guard.unlock();
        if (!rclcpp::ok()) return;
        process(scan);
        guard.lock();
        processing_ = false;
        idle_.notify_all();
      }
    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "Scan worker failed: %s", e.what());
      rclcpp::shutdown();
    }
  }

  void process(const Scan &scan) {
    karto::Pose2 odometry;
    if (!pose_helper_->getOdomPose(odometry, scan->header.stamp)) {
      RCLCPP_WARN(get_logger(), "Scan has no odometry transform; skipping localization");
      return;
    }
    {
      boost::mutex::scoped_lock map_lock(smapper_mutex_);
      boost::mutex::scoped_lock tf_lock(map_to_odom_mutex_);
      scan_header = scan->header;
    }
    auto *sensor = getLaser(scan);
    if (!sensor) {
      RCLCPP_WARN(get_logger(), "Scan sensor %s could not be initialized", scan->header.frame_id.c_str());
      return;
    }
    const MotionSample sample{rclcpp::Time(scan->header.stamp).nanoseconds(),
        odometry.GetX(), odometry.GetY(), odometry.GetHeading()};
    if (gate_->admit(sample, first_measurement_, isPaused(toolbox_types::NEW_MEASUREMENTS))) {
      first_measurement_ = false;
      LocalizationScope scope(saved_);
      addScan(sensor, scan, odometry);
    }
  }
 private:
  SavedGraph saved_;
  std::unique_ptr<MotionGate> gate_;
};
}  // namespace mapping_slam
