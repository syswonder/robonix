#pragma once

// 转向控制律：把目标中心误差换算成期望 angular.z（linear 恒为 0）。
//
// 死区非对称：正向（目标同侧收敛）用 deadband，反向（转过头、误差变号）用更大的
// deadband_on，避免转过头后立刻往回打。
class TurnController {
 public:
  TurnController(float angular_gain = 1.5f, float max_angular_z = 0.6f,
                 float deadband = 0.05f, float deadband_on = 0.10f,
                 bool invert_turn = false);

  float compute(float center_x, float image_width);

 private:
  float angular_gain_;
  float max_angular_z_;
  float deadband_;
  float deadband_on_;
  bool invert_turn_;
  float target_sign_ = 0.0f;  // 上次起转时目标所在侧：+1 右侧 / -1 左侧 / 0 未知
};
