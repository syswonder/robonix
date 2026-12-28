// SPDX-License-Identifier: MulanPSL-2.0
#pragma once
#include <cmath>
#include <cstdint>
#include <optional>

namespace mapping_slam {
struct MotionSample {
  int64_t nanoseconds;
  double x, y, yaw;
};

struct AdmissionPolicy {
  double translation_metres;
  double rotation_radians;
  int64_t minimum_interval_ns;
  int every_nth_scan;
};

// Motion thresholds are measured from the last admitted observation. Rejected
// scans must not consume a small step of a gradual rotation or translation.
class MotionGate {
 public:
  explicit MotionGate(AdmissionPolicy policy) : policy_(policy) {}

  bool admit(const MotionSample &sample, bool reset, bool paused, bool *below_motion = nullptr) {
    if (below_motion) *below_motion = false;
    ++received_;
    if (!std::isfinite(sample.x) || !std::isfinite(sample.y) || !std::isfinite(sample.yaw)) {
      return false;
    }
    if (reset || !reference_) {
      reference_ = sample;
      return true;
    }
    if (paused || policy_.every_nth_scan <= 0 || received_ % policy_.every_nth_scan != 0) {
      return false;
    }
    if (received_ < 5 || sample.nanoseconds - reference_->nanoseconds < policy_.minimum_interval_ns) {
      return false;
    }
    const double translation_squared = std::pow(sample.x - reference_->x, 2) +
        std::pow(sample.y - reference_->y, 2);
    const double rotation = std::abs(std::remainder(sample.yaw - reference_->yaw, 2. * std::acos(-1.)));
    // Retain the installed version's translation tolerance; add angular motion.
    const bool moved = translation_squared >= .8 * std::pow(policy_.translation_metres, 2);
    if (!moved && rotation < policy_.rotation_radians) {
      if (below_motion) *below_motion = true;
      return false;
    }
    reference_ = sample;
    return true;
  }
 private:
  AdmissionPolicy policy_;
  uint64_t received_ = 0;
  std::optional<MotionSample> reference_;
};
}  // namespace mapping_slam
