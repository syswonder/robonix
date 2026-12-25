// SPDX-License-Identifier: MulanPSL-2.0
// Actual upstream and fixed ROS callbacks, injected TF, no graph or robot I/O.
#include "localization_node.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
#include <stdexcept>
#include <string>
#include <type_traits>

template<class Base> class AdmissionProbe : public Base {
 public:
  explicit AdmissionProbe(rclcpp::NodeOptions options) : Base(options) {}
  ~AdmissionProbe() override {
    if constexpr (std::is_same_v<Base, mapping_slam::LocalizationNode>) this->stopWorker();
  }
  int admitted = 0;
  void feed(int step, double x, double yaw) {
    auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
    scan->header.frame_id = "test_laser";
    scan->header.stamp = rclcpp::Time(1000000000LL + step * 200000000LL);
    scan->angle_min = -karto::KT_PI; scan->angle_max = karto::KT_PI;
    scan->angle_increment = karto::KT_PI / 180.;
    scan->range_min = .05; scan->range_max = 10.; scan->ranges.assign(361, 3.);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "test_odom"; tf.child_frame_id = "test_base";
    tf.header.stamp = scan->header.stamp; tf.transform.translation.x = x;
    tf.transform.rotation.z = std::sin(yaw / 2.); tf.transform.rotation.w = std::cos(yaw / 2.);
    this->tf_->setTransform(tf, "test", false);
    tf.header.frame_id = "test_base"; tf.child_frame_id = "test_laser";
    tf.transform.translation.x = 0.; tf.transform.rotation.z = 0.; tf.transform.rotation.w = 1.;
    this->tf_->setTransform(tf, "test", true);
    this->laserCallback(scan);
    if constexpr (std::is_same_v<Base, mapping_slam::LocalizationNode>) {
      if (!this->waitForScanIdle(std::chrono::seconds(3))) {
        throw std::runtime_error("localization worker did not finish the scan");
      }
    }
  }
 protected:
  slam_toolbox::LocalizedRangeScan *addScan(slam_toolbox::LaserRangeFinder *,
      const sensor_msgs::msg::LaserScan::ConstSharedPtr &, slam_toolbox::Pose2 &) override {
    ++admitted;
    return nullptr;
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
  auto node = std::make_shared<AdmissionProbe<Base>>(options);
  node->configure();
  try {
    for (int i = 0; i <= 5; ++i) node->feed(i, 0., 0.);
    if (node->admitted != 1) throw std::runtime_error("stationary scans must not match repeatedly");
    node->feed(6, 0., .5 * heading);
    if (node->admitted != 1) throw std::runtime_error("below-threshold turn admitted");
    node->feed(7, 0., 1.1 * heading);
    if (node->admitted != (fixed ? 2 : 1)) throw std::runtime_error("rotation admission does not match expected behavior");
    node->feed(8, 0., 1.1 * heading);
    if (node->admitted != (fixed ? 2 : 1)) throw std::runtime_error("unchanged scan was admitted");
    node->feed(9, .2, 1.1 * heading);
    if (node->admitted != (fixed ? 3 : 2)) throw std::runtime_error("translation admission changed");
    std::cout << (fixed ? "Fixed callback admits pure rotation" : "Upstream callback skips pure rotation") << '\n';
  } catch (...) { rclcpp::shutdown(); throw; }
  rclcpp::shutdown();
}
int main(int argc, char **argv) {
  const std::string mode = argc > 1 ? argv[1] : "upstream";
  const bool fixed = mode != "upstream";
  const double heading = mode == "fixed_small" ? .025 : .1;
  rclcpp::init(argc, argv);
  try {
    if (fixed) exercise<mapping_slam::LocalizationNode>(true, heading);
    else exercise<slam_toolbox::LocalizationSlamToolbox>(false, heading);
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
