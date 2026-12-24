#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace outdoor_dwb_critics
{
struct Point
{
  double x, y;
};

struct Preview
{
  bool active = false;
  double curvature = 0.0;
  double weight = 1.0;

  double score(double speed, double turn_rate, double angular_velocity_weight = 0.0) const
  {
    if (!active) {
      return 0.0;
    }
    const double error = std::abs(turn_rate - speed * curvature);
    return weight * (error + angular_velocity_weight * turn_rate * turn_rate);
  }
};

// A non-zero cost (including unknown) disables the bias. The normal DWB
// collision and progress critics still evaluate every candidate.
template<typename CostAt>
bool clear_corridor(Point robot, double yaw, double lookahead, double half_width,
  double resolution, CostAt cost_at)
{
  // Bound the work under the controller's costmap lock on very fine grids.
  if (!(resolution >= 0.02) || !std::isfinite(resolution)) {
    return false;
  }
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double step = resolution * 0.5;
  for (double along = 0.0; along <= lookahead + half_width; along += step) {
    for (double side = -half_width; side <= half_width; side += step) {
      if (cost_at(robot.x + along * c - side * s, robot.y + along * s + side * c) != 0) {
        return false;
      }
    }
  }
  return true;
}

// The cropped plan can start behind the robot. Project onto its nearest segment,
// then follow the ordered path for one preview distance.
inline Preview straight_preview(
  const std::vector<Point> & path, Point robot, double yaw, Point goal, double lookahead,
  bool normalize_heading = false)
{
  if (path.size() < 2 || !std::isfinite(yaw) || !std::isfinite(lookahead) ||
    !std::isfinite(goal.x) || !std::isfinite(goal.y) ||
    lookahead < 1.0 || !(std::hypot(goal.x - robot.x, goal.y - robot.y) > 1.25))
  {
    return {};
  }
  double nearest = 0.45;
  size_t next = 0;
  Point foot{};
  for (size_t i = 1; i < path.size(); ++i) {
    const auto & a = path[i - 1];
    const double dx = path[i].x - a.x, dy = path[i].y - a.y;
    const double length2 = dx * dx + dy * dy;
    if (!std::isfinite(length2)) {
      return {};
    }
    if (length2 < 1e-12) {
      continue;
    }
    const double ratio = std::clamp(
      ((robot.x - a.x) * dx + (robot.y - a.y) * dy) / length2, 0.0, 1.0);
    const Point projection{a.x + ratio * dx, a.y + ratio * dy};
    const double distance = std::hypot(robot.x - projection.x, robot.y - projection.y);
    if (distance < nearest) {
      nearest = distance;
      foot = projection;
      next = i;
    }
  }
  if (!next) {
    return {};
  }
  Point target = foot;
  double remaining = lookahead;
  size_t end = next;
  for (; end < path.size(); ++end) {
    const double dx = path[end].x - target.x, dy = path[end].y - target.y;
    const double length = std::hypot(dx, dy);
    if (length >= remaining) {
      target = {target.x + dx * remaining / length, target.y + dy * remaining / length};
      remaining = 0.0;
      break;
    }
    remaining -= length;
    target = path[end];
  }
  const double dx = target.x - foot.x, dy = target.y - foot.y;
  const double chord = std::hypot(dx, dy);
  if (chord < 1.0 || chord < 0.97 * (lookahead - remaining)) {
    return {};
  }
  for (size_t i = next; i < end; ++i) {
    const double deviation = dx * (path[i].y - foot.y) - dy * (path[i].x - foot.x);
    if (std::abs(deviation) > 0.08 * chord) {
      return {};
    }
  }
  const double c = std::cos(yaw), s = std::sin(yaw);
  if (dx * c + dy * s < std::cos(0.45) * chord) {
    return {};
  }
  // Short plans near a handoff keep the full preview gain to avoid a steering spike.
  const double lateral = (target.y - robot.y) * c - (target.x - robot.x) * s;
  if (normalize_heading) {
    // Same moving-steering law as the October tracker: omega = v * 2 sin(alpha) / L.
    const double distance = std::hypot(target.x - robot.x, target.y - robot.y);
    if (!std::isfinite(distance) || distance < 1.0e-6) {
      return {};
    }
    return {true, 2.0 * (lateral / distance) / lookahead};
  }
  return {true, 2.0 * lateral / (lookahead * lookahead)};
}

inline Preview tracking_preview(
  const std::vector<Point> & path, Point robot, double yaw, Point goal,
  double gate_lookahead, bool october_tracking, double forward_speed)
{
  const auto gate = straight_preview(path, robot, yaw, goal, gate_lookahead);
  if (!gate.active || !october_tracking) {
    return gate;
  }
  if (!std::isfinite(forward_speed) || forward_speed < 0.0) {
    return {};
  }
  // Use October's two distances up to 0.2 m/s, then extend the preview to
  // the existing straight corridor distance at Ranger's cruise speed.
  // Every candidate in one cycle shares the same measured-speed reference.
  const double intermediate = std::min(1.5, gate_lookahead);
  const double low_speed_blend = std::clamp(forward_speed / 0.2, 0.0, 1.0);
  const double cruise_blend = std::clamp((forward_speed - 0.2) / 0.2, 0.0, 1.0);
  const double lookahead = 1.0 + (intermediate - 1.0) * low_speed_blend +
    (gate_lookahead - intermediate) * cruise_blend;
  // Keep the larger preview for verifying the path geometry and cost corridor.
  return straight_preview(path, robot, yaw, goal, lookahead, true);
}

// Keep the measured-pose gate. A prediction may remove the straight bias,
// but must never activate it in a blocked corridor or on a bend.
inline Preview predicted_preview(
  Preview measured, const std::vector<Point> & path, Point robot, double yaw, Point goal,
  double lookahead, double fade_curvature, bool october_tracking = false,
  double forward_speed = 0.0)
{
  if (!measured.active || fade_curvature == 0.0) {
    return measured;
  }
  if (!std::isfinite(robot.x) || !std::isfinite(robot.y) ||
    !std::isfinite(fade_curvature) || fade_curvature < 0.0)
  {
    return {};
  }
  auto result = tracking_preview(path, robot, yaw, goal, lookahead, october_tracking, forward_speed);
  if (!result.active || std::abs(result.curvature) >= fade_curvature) {
    return {};
  }
  result.weight = 1.0 - std::abs(result.curvature) / fade_curvature;
  return result;
}
}  // namespace outdoor_dwb_critics
