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
    // 捕获态：选面积最大的框
    float best_area = -1.0f;
    for (const auto& d : dets) {
      const float a = d.area();
      if (a > best_area) {
        best_area = a;
        box = &d;
      }
    }
  } else {
    // 跟踪态：在上一中心附近窗口内选最近的框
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
      return lose();  // 窗口内没有框 → 目标暂时丢失
    }
  }

  if (box == nullptr) {
    return lose();
  }

  const float new_x = box->center_x();
  if (!center_x_) {
    center_x_ = new_x;  // 首帧/重新捕获直接采用
  } else {
    center_x_ = alpha_ * new_x + (1.0f - alpha_) * (*center_x_);
  }
  lost_ = 0;
  return center_x_;
}

std::optional<float> PersonTracker::lose() {
  // 目标丢失一帧：保持当前中心，连续丢失达到 lose_frames 后回捕获态。
  ++lost_;
  if (lost_ >= lose_frames_) {
    center_x_.reset();
  }
  return center_x_;
}
