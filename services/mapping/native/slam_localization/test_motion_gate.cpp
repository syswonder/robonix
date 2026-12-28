// SPDX-License-Identifier: MulanPSL-2.0
#include "motion_gate.h"
#include <iostream>
#include <limits>
#include <stdexcept>
using mapping_slam::AdmissionPolicy;
using mapping_slam::MotionGate;
using mapping_slam::MotionSample;
void require(bool value, const char *message) {
  if (!value) throw std::runtime_error(message);
}
int main() {
  // Vary thresholds instead of encoding any robot's motion profile.
  for (double turn_threshold : {.03, .1, .4}) {
    MotionGate gate({.2, turn_threshold, 100, 1});
    require(gate.admit({0, 0., 0., 0.}, true, false), "initial observation");
    for (int i = 1; i <= 4; ++i) {
      require(!gate.admit({100 * i, 0., 0., 0.}, false, false), "stationary scan");
    }
    bool below = false;
    require(!gate.admit({500, 0., 0., .4 * turn_threshold}, false, false, &below) && below, "small turn");
    require(!gate.admit({510, 0., 0., 0.}, false, true, &below) && !below, "paused is not stationary");
    require(gate.admit({600, 0., 0., 1.1 * turn_threshold}, false, false), "cumulative turn");
    require(!gate.admit({650, 1., 0., 3. * turn_threshold}, false, false), "time limit");
    require(!gate.admit({800, 1., 0., 3. * turn_threshold}, false, true), "pause");
    require(gate.admit({900, .18, 0., 1.1 * turn_threshold}, false, false), "translation tolerance");
    require(gate.admit({910, 10., 10., 2.}, true, false), "reset");
    require(!gate.admit({1100, 10., 10., 2.}, false, false), "reset reference");
  }
  MotionGate throttled({.2, .1, 0, 2});
  require(throttled.admit({0, 0., 0., 0.}, true, false), "throttle first");
  for (int i = 1; i <= 4; ++i) require(!throttled.admit({i, 0., 0., .5}, false, false), "warm-up or throttle");
  require(throttled.admit({5, 0., 0., .5}, false, false), "throttle admits turn");
  MotionGate wrapped({.2, .1, 0, 1});
  require(wrapped.admit({0, 0., 0., 3.13}, true, false), "angle reference");
  for (int i = 1; i <= 4; ++i) require(!wrapped.admit({i, 0., 0., -3.13}, false, false), "angle wrap");
  require(wrapped.admit({5, 0., 0., -2.9}, false, false), "turn across pi");
  require(!wrapped.admit({6, 0., 0., std::numeric_limits<double>::quiet_NaN()}, false, false), "invalid pose");
  MotionGate separate({.2, .1, 0, 1});
  require(separate.admit({0, 100., 100., 0.}, true, false), "independent node state");
  std::cout << "PASS generic translation/rotation admission policy\n";
}
