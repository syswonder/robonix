#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <vector>

namespace outdoor_dwb_critics
{
struct SteeringState
{
  double x, y, yaw, turn_rate;
};

// Called once after critic preparation, before DWB samples any trajectories.
// The state is the end of the same replay used by the trajectory generator.
class SteeringPredictionConsumer
{
public:
  virtual ~SteeringPredictionConsumer() = default;
  virtual void apply_prediction(const SteeringState & state) = 0;
};

struct TurnCommand
{
  double time, turn_rate;
};

struct TimedSteeringState
{
  double elapsed;
  SteeringState state;
};

// Replay the commands between now - delay and now. Keep the measured
// forward speed over this short horizon and model the steering response.
inline std::vector<TimedSteeringState> predict_steering(
  SteeringState state, double speed, const std::deque<TurnCommand> & history,
  double now, double delay, double response_time, double gain)
{
  constexpr double maximum_gap = 0.15;
  constexpr double step = 0.05;
  if (delay <= 0.0 || history.empty() || history.back().time > now ||
    now - history.back().time > maximum_gap)
  {
    return {};
  }
  const double start = now - delay;
  auto after = std::upper_bound(
    history.begin(), history.end(), start, [](double time, const TurnCommand & command) {
      return time < command.time;
    });
  if (after == history.begin()) {
    return {};
  }
  auto command = std::prev(after);
  double time = start;
  std::vector<TimedSteeringState> states{{0.0, state}};
  while (now - time > 1.e-7) {
    const auto next = std::next(command);
    const double end = next == history.end() ? now : next->time;
    if (end - command->time > maximum_gap) {
      return {};
    }
    const double next_time = std::min(time + step, end);
    const double dt = next_time - time;
    time = next_time;
    state.turn_rate += -std::expm1(-dt / response_time) *
      (gain * command->turn_rate - state.turn_rate);
    const double turn = dt * state.turn_rate;
    state.x += dt * speed * std::cos(state.yaw + 0.5 * turn);
    state.y += dt * speed * std::sin(state.yaw + 0.5 * turn);
    state.yaw += turn;
    states.push_back({time - start, state});
    if (next != history.end() && time >= end) {
      command = next;
    }
  }
  return states;
}
}  // namespace outdoor_dwb_critics
