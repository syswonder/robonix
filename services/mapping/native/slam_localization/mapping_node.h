// SPDX-License-Identifier: MulanPSL-2.0
#pragma once
#include <slam_toolbox/slam_toolbox_async.hpp>
#include "motion_gate.h"
#include <slam_toolbox/visualization_utils.hpp>
#include <mutex>
#include <memory>
#include <chrono>
#include <algorithm>
#include <std_msgs/msg/int64_multi_array.hpp>

namespace mapping_slam {
// The upstream outer filter discards pure turns before Karto can check yaw.
// Keep the asynchronous mapping backend, including its graph restore services.
class MappingNode : public slam_toolbox::AsynchronousSlamToolbox {
 public:
  using AsynchronousSlamToolbox::AsynchronousSlamToolbox;

  void configure() override {
    // Humble 2.6.10 starts its non-virtual visualization loop in configure().
    // Use the same setup hooks and TF loop, but start our own grid worker.
    setParams();
    setROSInterfaces();
    setSolver();
    auto self = shared_from_this();
    laser_assistant_ = std::make_unique<laser_utils::LaserAssistant>(self, tf_.get(), base_frame_);
    pose_helper_ = std::make_unique<pose_utils::GetPoseHelper>(tf_.get(), base_frame_, odom_frame_);
    scan_holder_ = std::make_unique<laser_utils::ScanHolder>(lasers_);
    if (use_map_saver_) map_saver_ = std::make_unique<map_saver::MapSaver>(self, map_name_);
    closure_assistant_ = std::make_unique<loop_closure_assistant::LoopClosureAssistant>(
        self, smapper_->getMapper(), scan_holder_.get(), state_, processor_type_);
    reprocessing_transform_.setIdentity();
    const double period = declare_parameter("transform_publish_period", .05);
    const double interval = declare_parameter("map_update_interval", 10.);
    map_.map.info.resolution = resolution_;
    map_.map.info.origin.orientation.w = 1.;
    map_.map.header.frame_id = map_frame_;
    // The upstream callback reads dimensions before locking. Synchronize the
    // entire read with the swap, including the first non-empty grid.
    using GetMap = nav_msgs::srv::GetMap;
    ssMap_.reset();
    ssMap_ = create_service<GetMap>("slam_toolbox/dynamic_map",
        [this](GetMap::Request::SharedPtr, GetMap::Response::SharedPtr response) {
          boost::mutex::scoped_lock lock(smapper_mutex_);
          *response = map_;
        });
    progress_ = create_publisher<Progress>("/slam_toolbox/mapping_progress", rclcpp::SensorDataQoS());
    gate_ = std::make_unique<MotionGate>(AdmissionPolicy{
        get_parameter("minimum_travel_distance").as_double(),
        get_parameter("minimum_travel_heading").as_double(),
        minimum_time_interval_.nanoseconds(), throttle_scans_});
    threads_.push_back(std::make_unique<boost::thread>([this, period] {
      publishTransformLoop(period);
    }));
    threads_.push_back(std::make_unique<boost::thread>([this, interval] {
      rclcpp::Rate rate(1. / interval);
      while (rclcpp::ok()) {
        try {
          if (sst_->get_subscription_count()) redraw();
          if (!isPaused(toolbox_types::VISUALIZING_GRAPH)) {
            boost::mutex::scoped_lock lock(smapper_mutex_);
            closure_assistant_->publishGraph();
          }
        } catch (const karto::Exception &e) {
          RCLCPP_ERROR(get_logger(), "Karto redraw: %s", e.GetErrorMessage().c_str());
        } catch (const std::exception &e) {
          if (rclcpp::ok()) RCLCPP_ERROR(get_logger(), "Map redraw: %s", e.what());
        }
        rate.sleep();
      }
    }));
  }

  // Drain upstream workers while the node and Karto sensor registry are alive.
  // Call only after ROS shutdown. The base destructor joins remaining threads.
  void joinAfterShutdown() {
    for (auto &thread : threads_) if (thread->joinable()) thread->join();
    threads_.clear();
  }

 protected:
  // Karto resolves sensor names through its global registry even on copies.
  // Exclude registry mutations through publication, never ordinary matching.
  // Lock order: registry -> mapper -> TF.
  bool deserializePoseGraphCallback(
      const std::shared_ptr<rmw_request_id_t> header,
      const slam_toolbox::srv::DeserializePoseGraph::Request::SharedPtr req,
      slam_toolbox::srv::DeserializePoseGraph::Response::SharedPtr res) override {
    std::lock_guard<std::mutex> registry(registry_mutex_);
    return AsynchronousSlamToolbox::deserializePoseGraphCallback(header, req, res);
  }

  struct Snapshot {
    std::vector<std::unique_ptr<karto::LocalizedRangeScan>> storage;
    karto::LocalizedRangeScanVector scans;
    kt_int32u minimum;
    double threshold;
    nav_msgs::msg::OccupancyGrid map;
  };

  void capture(Snapshot &out) {
    boost::mutex::scoped_lock lock(smapper_mutex_);
    auto *mapper = smapper_->getMapper();
    if (!mapper->GetGraph()) return;
    const auto scans = mapper->GetAllProcessedScans();
    out.storage.reserve(scans.size());
    out.scans.reserve(scans.size());
    for (const auto *scan : scans) {
      auto copy = std::make_unique<karto::LocalizedRangeScan>(
          scan->GetSensorName(), scan->GetRangeReadingsVector());
      copy->SetOdometricPose(scan->GetOdometricPose());
      copy->SetCorrectedPose(scan->GetCorrectedPose());
      out.scans.push_back(copy.get());
      out.storage.push_back(std::move(copy));
    }
    out.minimum = static_cast<kt_int32u>(mapper->getParamMinPassThrough());
    out.threshold = mapper->getParamOccupancyThreshold();
    out.map.header.frame_id = map_frame_;
    out.map.header.stamp = scan_header.stamp;
    out.map.info.resolution = resolution_;
    out.map.info.origin.orientation.w = 1.;
  }

  void redraw() {
    std::lock_guard<std::mutex> registry(registry_mutex_);
    Snapshot snapshot;
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    capture(snapshot);
    if (snapshot.scans.empty()) return;
    const auto copied = Clock::now();
    std::unique_ptr<karto::OccupancyGrid> grid(karto::OccupancyGrid::CreateFromScans(
        snapshot.scans, resolution_, snapshot.minimum, snapshot.threshold));
    if (!grid || !rclcpp::ok()) return;
    vis_utils::toNavMap(grid.get(), snapshot.map);
    auto message = std::make_unique<nav_msgs::msg::OccupancyGrid>(snapshot.map);
    {
      boost::mutex::scoped_lock lock(smapper_mutex_);
      std::swap(map_.map, snapshot.map);
    }
    sst_->publish(std::move(message));
    sstm_->publish(map_.map.info);
    using Ms = std::chrono::duration<double, std::milli>;
    RCLCPP_DEBUG(get_logger(), "nodes=%zu snapshot_with_wait_ms=%.1f redraw_ms=%.1f",
        snapshot.scans.size(), Ms(copied-start).count(), Ms(Clock::now()-copied).count());
  }

  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override {
    // Separate executor/input latency from mapper contention. Keep the
    // upstream lock order and sensor stamp, and log only after unlocking.
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    const auto stamp = rclcpp::Time(scan->header.stamp).nanoseconds();
    const double age_ms = (now().nanoseconds() - stamp) / 1e6;
    Clock::time_point acquired;
    {
      boost::mutex::scoped_lock map_lock(smapper_mutex_);
      acquired = Clock::now();
      boost::mutex::scoped_lock tf_lock(map_to_odom_mutex_);
      scan_header = scan->header;
    }
    const double wait_ms = std::chrono::duration<double, std::milli>(acquired - start).count();
    const double tf_ms = std::chrono::duration<double, std::milli>(Clock::now() - acquired).count();
    if (wait_ms >= 20 || tf_ms >= 20 || age_ms >= 250) {
      RCLCPP_WARN(get_logger(), "scan_ns=%lld input_age_ms=%.1f mapper_wait_ms=%.1f tf_section_ms=%.1f",
                  static_cast<long long>(stamp), age_ms, wait_ms, tf_ms);
    }
    karto::Pose2 pose;
    if (!pose_helper_->getOdomPose(pose, scan->header.stamp)) {
      RCLCPP_WARN(get_logger(), "No odometry transform for mapping scan");
      return;
    }
    karto::LaserRangeFinder *laser;
    if (lasers_.count(scan->header.frame_id)) {
      laser = getLaser(scan);
    } else {
      std::lock_guard<std::mutex> registry(registry_mutex_);
      laser = getLaser(scan);
    }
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
      const auto match_start = Clock::now();
      last_match_ = addScan(laser, scan, pose) ? sample.nanoseconds : 0;
      const double match_ms =
          std::chrono::duration<double, std::milli>(Clock::now() - match_start).count();
      if (match_ms >= 100) {
        RCLCPP_WARN(get_logger(), "scan_ns=%lld add_scan_ms=%.1f",
                    static_cast<long long>(stamp), match_ms);
      }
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
  std::mutex registry_mutex_;
  using Progress = std_msgs::msg::Int64MultiArray;
  rclcpp::Publisher<Progress>::SharedPtr progress_;
  int64_t last_match_ = 0;
  std::unique_ptr<MotionGate> gate_;
};
}  // namespace mapping_slam
