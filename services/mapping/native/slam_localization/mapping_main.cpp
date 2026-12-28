// SPDX-License-Identifier: MulanPSL-2.0
#include "mapping_node.h"
#include "stack_limit.h"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  mapping_slam::configureStackLimit();
  auto node = std::make_shared<mapping_slam::MappingNode>(rclcpp::NodeOptions());
  node->configure();
  node->loadPoseGraphByParams();
  RCLCPP_INFO(node->get_logger(), "Mapping scan gate: translation OR heading");
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  node->joinAfterShutdown();
  return 0;
}
