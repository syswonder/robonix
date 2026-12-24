#include <stdexcept>
#include "steering_prediction.hpp"

using outdoor_dwb_critics::predict_steering;
using outdoor_dwb_critics::SteeringState;
using outdoor_dwb_critics::TurnCommand;

void check(bool pass, const char * message)
{
  if (!pass) {
    throw std::runtime_error(message);
  }
}

int main()
{
  const SteeringState start{0., 0., 0., 0.};
  std::deque<TurnCommand> history;
  for (int i = 0; i < 12; ++i) {
    history.push_back({i * 0.05, 0.});
  }
  const auto straight = predict_steering(start, .4, history, .55, .5, .2, 1.);
  check(!straight.empty() && std::abs(straight.back().elapsed - .5) < 1e-10, "replay duration");
  check(std::abs(straight.back().state.x - .2) < 1e-10, "straight distance");
  check(straight.back().state.y == 0., "straight lateral position");
  for (auto & command : history) {
    command.turn_rate = .2;
  }
  const auto turn = predict_steering(start, .4, history, .55, .5, .2, .95);
  check(turn.size() == straight.size(), "one sample per integration step");
  check(turn.back().state.y > 0., "positive turn");
  check(
    std::abs(turn.back().state.turn_rate - .19 * (1. - std::exp(-.5 / .2))) < 1e-10,
    "first-order steering response");
  check(predict_steering(start, .4, history, .55, 0., .2, 1.).empty(), "compensation disabled");
  check(predict_steering(start, .4, history, .75, .5, .2, 1.).empty(), "stale history");
  check(predict_steering(start, .4, history, .55, .6, .2, 1.).empty(), "incomplete startup history");
  history.erase(history.begin() + 3, history.begin() + 7);
  check(predict_steering(start, .4, history, .55, .5, .2, 1.).empty(), "missing samples");
}
