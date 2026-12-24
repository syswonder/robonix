#pragma once

#include <optional>
#include <vector>

#include "detector.hpp"

// 单目标跟踪：无目标时选最大框，锁定后在搜索窗口内选最近框，x 做 EMA 平滑。
class PersonTracker {
 public:
  PersonTracker(float search_ratio = 0.3f, float alpha = 0.3f, int lose_frames = 5);

  // 返回平滑后的目标中心 x（std::nullopt = 无目标）。
  std::optional<float> update(const std::vector<Detection>& dets, float width);

 private:
  std::optional<float> lose();

  float search_ratio_;
  float alpha_;
  int lose_frames_;
  std::optional<float> center_x_;
  int lost_ = 0;
};
