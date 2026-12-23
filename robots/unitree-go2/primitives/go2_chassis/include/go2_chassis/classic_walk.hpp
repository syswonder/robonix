#pragma once

#include <cmath>
#include <cstdint>

#include "go2_chassis/safety_guard.hpp"

namespace go2_chassis {

// Local readback for the audited 100/2010 pair only. No timer issues commands.
// A request or an acknowledged disarm invalidates *all* earlier telemetry,
// including a frame still queued in DDS. Repeated samples cannot buy dwell.
class ClassicWalkReadback {
 public:
  enum class State { kWaiting, kSelectable, kReady };

  void Reset(std::uint64_t after_ns) {
    last_ns_ = after_ns;
    marker_ = 0;
    count_ = 0;
  }

  void Observe(std::uint64_t source_ns, double receipt_sec,
               std::uint32_t marker, double speed_mps, double yaw_rps) {
    if (source_ns <= last_ns_) {
      return;
    }
    const bool stationary =
        std::abs(speed_mps) <= kStationaryHoldMaximumSportLinearMps &&
        std::abs(yaw_rps) <= kStationaryHoldMaximumSportYawRps;
    if ((marker != 100U && marker != 2010U) || !stationary) {
      Reset(source_ns);
      return;
    }
    if (marker != marker_ || source_ns - last_ns_ > kMaxGapNs ||
        !FreshValidReceipt(true, receipt_sec_, receipt_sec, kMaxGapSec)) {
      first_ns_ = source_ns;
      count_ = 0;
    }
    ++count_;
    marker_ = marker;
    last_ns_ = source_ns;
    receipt_sec_ = receipt_sec;
  }

  State Get(double now_sec) const {
    if (count_ < 3 || last_ns_ - first_ns_ < kDwellNs ||
        !FreshValidReceipt(true, receipt_sec_, now_sec, kMaxGapSec)) {
      return State::kWaiting;
    }
    return marker_ == 2010U ? State::kReady : State::kSelectable;
  }

 private:
  // Brief returns to 100 (16–20 ms) appear in the handset recordings.
  static constexpr std::uint64_t kDwellNs = 80'000'000;
  static constexpr std::uint64_t kMaxGapNs = 200'000'000;
  static constexpr double kMaxGapSec = kMaxGapNs * 1e-9;
  std::uint64_t first_ns_{0}, last_ns_{0};
  std::uint32_t marker_{0}, count_{0};
  double receipt_sec_{0};
};

}  // namespace go2_chassis
