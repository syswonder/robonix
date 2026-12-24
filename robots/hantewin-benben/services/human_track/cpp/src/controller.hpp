#pragma once

// Turn control law: convert target center error into desired angular.z (linear is always 0).
//
// Asymmetric deadband: the forward direction (converging on the same side as the
// target) uses deadband; the reverse direction (overshoot, error sign flips) uses a
// larger deadband_on to avoid immediately correcting back after overshooting.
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
  float target_sign_ = 0.0f;  // last turn start target side: +1 right / -1 left / 0 unknown
};
