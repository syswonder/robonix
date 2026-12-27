// SPDX-License-Identifier: MulanPSL-2.0
// Feed the real asynchronous callback and inspect Karto's graph after matching.
#include "mapping_node.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
#include <future>
#include <cstring>
#include <set>
#include <type_traits>
#include <stdexcept>

template<class Base> class GraphProbe : public Base {
 public:
  explicit GraphProbe(rclcpp::NodeOptions options) : Base(options) {}
  void shutdown() {
    rclcpp::shutdown();
    if constexpr (std::is_same_v<Base, mapping_slam::MappingNode>) {
      this->joinAfterShutdown();
    } else {
      for (auto &thread : this->threads_) if (thread->joinable()) thread->join();
      this->threads_.clear();
    }
  }

  void feed(int step, double x, double yaw) {
    auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
    scan->header.frame_id = "test_laser";
    scan->header.stamp = rclcpp::Time(1000000000LL + step * 200000000LL);
    scan->angle_min = -karto::KT_PI; scan->angle_max = karto::KT_PI;
    scan->angle_increment = karto::KT_PI / 180.;
    scan->range_min = .05; scan->range_max = 10.; scan->ranges.assign(361, 3.);
    // Ray cast against a rectangular room with the sensor at (x, 0).
    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      double a = yaw + scan->angle_min + i * scan->angle_increment;
      double c = std::cos(a), s = std::sin(a);
      scan->ranges[i] = std::min((c > 0 ? 4. - x : 2. + x) / std::abs(c),
                                 (s > 0 ? 3. : 2.) / std::abs(s));
    }
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "test_odom"; tf.child_frame_id = "test_base";
    tf.header.stamp = scan->header.stamp; tf.transform.translation.x = x;
    tf.transform.rotation.z = std::sin(yaw / 2.); tf.transform.rotation.w = std::cos(yaw / 2.);
    this->tf_->setTransform(tf, "test", false);
    tf.header.frame_id = "test_base"; tf.child_frame_id = "test_laser";
    tf.transform.translation.x = 0.; tf.transform.rotation.z = 0.; tf.transform.rotation.w = 1.;
    this->tf_->setTransform(tf, "test", true);
    this->laserCallback(scan);
  }

  // Isolated test only. The upstream TF publisher consumes scan_header
  // under the TF mutex, even if a grid rebuild holds the mapper mutex.
  void checkContention(double yaw) {
    using namespace std::chrono_literals;
    auto stamp = [this] {
      boost::mutex::scoped_lock lock(this->map_to_odom_mutex_);
      return rclcpp::Time(this->scan_header.stamp).nanoseconds();
    };
    boost::mutex::scoped_lock lock(this->smapper_mutex_);
    const auto before = stamp();
    std::promise<void> started;
    auto ready = started.get_future();
    auto callback = std::async(std::launch::async, [&] {
      started.set_value();
      feed(41, .2, yaw);
    });
    ready.wait();
    const auto status = callback.wait_for(120ms);
    const auto during = stamp();
    lock.unlock();
    callback.get();
    const auto after = stamp();
    std::cout << "blocked_ms=120 tf_source_ns=" << before << "," << during << "," << after << std::endl;
    if (status != std::future_status::timeout || before != 9000000000LL ||
        during != before || after != 9200000000LL)
      throw std::runtime_error("unexpected TF source during simulated mapper contention");
  }

  // Exercise a deep copy with a stable sensor registry. Mutate the live graph
  // before rendering, then compare to the grid at capture time.
  void checkSnapshot(double yaw) {
    typename Base::Snapshot snapshot;
    this->capture(snapshot);
    boost::mutex::scoped_lock lock(this->smapper_mutex_);
    std::unique_ptr<karto::OccupancyGrid> expected(this->smapper_->getOccupancyGrid(.05));
    lock.unlock();
    feed(42, .4, yaw);
    std::unique_ptr<karto::OccupancyGrid> actual(karto::OccupancyGrid::CreateFromScans(
        snapshot.scans, .05, snapshot.minimum, snapshot.threshold));
    if (!actual || !expected || actual->GetWidth() != expected->GetWidth() ||
        actual->GetHeight() != expected->GetHeight() ||
        actual->GetCoordinateConverter()->GetOffset() != expected->GetCoordinateConverter()->GetOffset() ||
        std::memcmp(actual->GetDataPointer(), expected->GetDataPointer(), expected->GetDataSize()))
      throw std::runtime_error("snapshot grid mismatch");

    // Subscribe so the actual worker redraws. Inspect its cached service map
    // under the same mutex used by the dynamic_map handler.
    using Grid = nav_msgs::msg::OccupancyGrid;
    auto sub = this->template create_subscription<Grid>(
        this->map_name_, 1, [](Grid::ConstSharedPtr) {});
    Grid reference;
    reference.info.resolution = .05;
    lock.lock();
    std::unique_ptr<karto::OccupancyGrid> current(this->smapper_->getOccupancyGrid(.05));
    vis_utils::toNavMap(current.get(), reference);
    lock.unlock();
    for (int attempt = 0; attempt < 300; ++attempt) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      boost::mutex::scoped_lock read(this->smapper_mutex_);
      auto &map = this->map_.map;
      if (rclcpp::Time(map.header.stamp).nanoseconds() != 9400000000LL) continue;
      if (map.header.frame_id != "test_map" || map.data != reference.data ||
          map.info.width != reference.info.width || map.info.height != reference.info.height)
        throw std::runtime_error("worker map mismatch");
      std::cout << "worker map verified" << std::endl;
      return;
    }
    throw std::runtime_error("worker map timeout");
  }

  void expect(size_t expected, const char *stage) {
    boost::mutex::scoped_lock lock(this->smapper_mutex_);
    auto *graph = this->smapper_->getMapper()->GetGraph();
    size_t count = 0;
    if (graph) for (const auto &sensor : graph->GetVertices()) count += sensor.second.size();
    std::cout << stage << " vertices=" << count << std::endl;
    std::unique_ptr<karto::OccupancyGrid> grid(this->smapper_->getOccupancyGrid(.05));
    if (!grid || !grid->GetWidth() || !grid->GetHeight()) throw std::runtime_error("empty grid");
    if (count != expected) throw std::runtime_error(stage);
    const auto &vertices = graph->GetVertices().begin()->second;
    std::set<int> reached{vertices.begin()->second->GetObject()->GetUniqueId()};
    for (size_t before = 0; before != reached.size();) {
      before = reached.size();
      for (auto *edge : graph->GetEdges()) {
        int a = edge->GetSource()->GetObject()->GetUniqueId();
        int b = edge->GetTarget()->GetObject()->GetUniqueId();
        if (reached.count(a)) reached.insert(b);
        if (reached.count(b)) reached.insert(a);
      }
    }
    if (reached.size() != count) throw std::runtime_error("disconnected graph");
    const auto pose = vertices.rbegin()->second->GetObject()->GetCorrectedPose();
    if (!std::isfinite(pose.GetHeading()) || !std::isfinite(pose.GetX()) || !std::isfinite(pose.GetY()))
      throw std::runtime_error("nonfinite pose");
  }
};

template<class Base> void exercise(bool fixed, double heading) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("base_frame", "test_base"),
      rclcpp::Parameter("odom_frame", "test_odom"), rclcpp::Parameter("map_frame", "test_map"),
      rclcpp::Parameter("minimum_travel_distance", .1),
      rclcpp::Parameter("minimum_travel_heading", heading),
      rclcpp::Parameter("minimum_time_interval", .2),
      rclcpp::Parameter("transform_publish_period", 0.),
      rclcpp::Parameter("resolution", .05),
      rclcpp::Parameter("map_update_interval", .05)});
  auto node = std::make_shared<GraphProbe<Base>>(options);
  node->configure();
  try {
    for (int i = 0; i <= 5; ++i) node->feed(i, 0., 0.);
    node->expect(1, "stationary");
    node->feed(6, 0., .5 * heading);
    node->expect(1, "small turn");
    node->feed(7, 0., 1.1 * heading);
    node->expect(fixed ? 2 : 1, "turn");
    node->feed(8, 0., 1.1 * heading);
    node->expect(fixed ? 2 : 1, "stopped");
    // 30 six-degree steps from a positive heading cross the +/-pi boundary.
    for (int step = 1; step <= 30; ++step) {
      node->feed(8 + step, 0., 1.1 * heading + step * karto::KT_PI / 30.);
      node->expect(fixed ? 2 + step : 1, "continuous turn");
    }
    node->feed(39, 0., 1.1 * heading + karto::KT_PI);
    node->expect(fixed ? 32 : 1, "stopped after half turn");
    node->feed(40, .2, 1.1 * heading + karto::KT_PI);
    node->expect(fixed ? 33 : 2, "translation");
    if constexpr (std::is_same_v<Base, mapping_slam::MappingNode>) {
      node->checkContention(1.1 * heading + karto::KT_PI);
      node->checkSnapshot(1.1 * heading + karto::KT_PI);
      node->expect(34, "translation after snapshot");
    }
  } catch (...) { node->shutdown(); throw; }
  node->shutdown();
}
int main(int argc, char **argv) {
  const std::string mode = argc > 1 ? argv[1] : "upstream";
  const bool fixed = mode != "upstream";
  const double heading = mode == "fixed_small" ? .025 : .1;
  rclcpp::init(argc, argv);
  try {
    if (fixed) exercise<mapping_slam::MappingNode>(true, heading);
    else exercise<slam_toolbox::AsynchronousSlamToolbox>(false, heading);
    return 0;
  } catch (const karto::Exception &error) {
    std::cerr << error.GetErrorMessage() << std::endl;
    return 1;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
