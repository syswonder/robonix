#include "controller.hpp"

#include <algorithm>
#include <cmath>

TurnController::TurnController(float angular_gain, float max_angular_z,
                               float deadband, float deadband_on,
                               bool invert_turn)
    : angular_gain_(angular_gain),
      max_angular_z_(max_angular_z),
      deadband_(deadband),
      deadband_on_(std::max(deadband, deadband_on)),
      invert_turn_(invert_turn) {}

float TurnController::compute(float center_x, float image_width) {
  if (image_width <= 0.0f) {
    return 0.0f;
  }
  const float half = image_width / 2.0f;
  const float error = (center_x - half) / half;  // 正 = 目标在图像右侧

  // 非对称死区：目标侧(正向)边界 deadband，反侧(转过头)边界 deadband_on。
  float lo = -deadband_;
  float hi = deadband_;
  if (target_sign_ > 0.0f) {
    lo = -deadband_on_;  // 上次目标在右：左为反
    hi = deadband_;
  } else if (target_sign_ < 0.0f) {
    lo = -deadband_;     // 上次目标在左：右为反
    hi = deadband_on_;
  }

  if (error >= lo && error <= hi) {
    return 0.0f;  // 死区内不转（保留 target_sign_）
  }

  // 需要转：记住目标侧为当前误差侧
  target_sign_ = (error > 0.0f) ? 1.0f : -1.0f;

  float wz = -angular_gain_ * error;
  if (invert_turn_) {
    wz = -wz;
  }
  return std::max(-max_angular_z_, std::min(max_angular_z_, wz));
}
