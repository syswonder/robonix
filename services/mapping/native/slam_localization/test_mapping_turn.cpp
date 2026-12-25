// SPDX-License-Identifier: MulanPSL-2.0
// Feed the real asynchronous callback and inspect Karto's graph after matching.
#include "mapping_node.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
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
