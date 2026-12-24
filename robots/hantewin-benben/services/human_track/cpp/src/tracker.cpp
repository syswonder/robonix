#include "tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

PersonTracker::PersonTracker(float search_ratio, float alpha, int lose_frames)
    : search_ratio_(search_ratio), alpha_(alpha), lose_frames_(lose_frames) {}

std::optional<float> PersonTracker::update(const std::vector<Detection>& dets,
                                           float width) {
  if (dets.empty()) {
    return lose();
  }

  const Detection* box = nullptr;
  if (!center_x_) {
    // Acquisition state: pick the box with the largest area
    float best_area = -1.0f;
    for (const auto& d : dets) {
      const float a = d.area();
      if (a > best_area) {
        best_area = a;
        box = &d;
      }
    }
  } else {
    // Tracking state: pick the nearest box within the window around the previous center
    const float window = search_ratio_ * width;
    float best_dist = std::numeric_limits<float>::infinity();
    for (const auto& d : dets) {
      const float dist = std::fabs(d.center_x() - *center_x_);
      if (dist <= window && dist < best_dist) {
        best_dist = dist;
        box = &d;
      }
    }
    if (box == nullptr) {
      return lose();  // no box in the window -> target temporarily lost
    }
  }

  if (box == nullptr) {
    return lose();
  }

  const float new_x = box->center_x();
  if (!center_x_) {
    center_x_ = new_x;  // adopt directly on first frame / re-acquisition
  } else {
    center_x_ = alpha_ * new_x + (1.0f - alpha_) * (*center_x_);
  }
  lost_ = 0;
  return center_x_;
}

std::optional<float> PersonTracker::lose() {
  // Target lost for a frame: keep the current center; return to acquisition state after lose_frames consecutive losses.
  ++lost_;
  if (lost_ >= lose_frames_) {
    center_x_.reset();
  }
  return center_x_;
}
