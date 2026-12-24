#pragma once

#include <optional>
#include <vector>

#include "detector.hpp"

// Single-target tracking: pick the largest box with no target, pick the nearest box within the search window after lock, EMA-smooth x.
class PersonTracker {
 public:
  PersonTracker(float search_ratio = 0.3f, float alpha = 0.3f, int lose_frames = 5);

  // Returns the smoothed target center x (std::nullopt = no target).
  std::optional<float> update(const std::vector<Detection>& dets, float width);

 private:
  std::optional<float> lose();

  float search_ratio_;
  float alpha_;
  int lose_frames_;
  std::optional<float> center_x_;
  int lost_ = 0;
};
