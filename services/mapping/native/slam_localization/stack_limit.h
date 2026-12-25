// SPDX-License-Identifier: MulanPSL-2.0
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sys/resource.h>
#include <stdexcept>

namespace mapping_slam {
inline void configureStackLimit() {
  auto config = std::make_shared<rclcpp::Node>("slam_toolbox");
  const auto bytes = config->declare_parameter<int64_t>("stack_size_to_use", 40000000);
  if (bytes > 0) {
    rlimit limits;
    if (getrlimit(RLIMIT_STACK, &limits) != 0) throw std::runtime_error("cannot read stack limit");
    if (limits.rlim_cur < static_cast<rlim_t>(bytes)) {
      limits.rlim_cur = bytes;
      if (setrlimit(RLIMIT_STACK, &limits) != 0) throw std::runtime_error("cannot set stack limit");
    }
  }
}
}  // namespace mapping_slam
