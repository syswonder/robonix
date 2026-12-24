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
  const float error = (center_x - half) / half;  // positive = target on the right side of the image

  // Asymmetric deadband: target side (positive) boundary is deadband, the opposite
  // side (overshoot) boundary is deadband_on.
  float lo = -deadband_;
  float hi = deadband_;
  if (target_sign_ > 0.0f) {
    lo = -deadband_on_;  // last target was right: left is opposite
    hi = deadband_;
  } else if (target_sign_ < 0.0f) {
    lo = -deadband_;     // last target was left: right is opposite
    hi = deadband_on_;
  }

  if (error >= lo && error <= hi) {
    return 0.0f;  // no turn inside the deadband (keep target_sign_)
  }

  // Need to turn: remember the target side as the current error side
  target_sign_ = (error > 0.0f) ? 1.0f : -1.0f;

  float wz = -angular_gain_ * error;
  if (invert_turn_) {
    wz = -wz;
  }
  return std::max(-max_angular_z_, std::min(max_angular_z_, wz));
}
