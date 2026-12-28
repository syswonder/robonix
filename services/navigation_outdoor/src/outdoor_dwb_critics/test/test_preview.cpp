#include <limits>
#include <stdexcept>
#include "straight_preview.hpp"

using outdoor_dwb_critics::clear_corridor;
using outdoor_dwb_critics::Point;
using outdoor_dwb_critics::predicted_preview;
using outdoor_dwb_critics::straight_preview;
using outdoor_dwb_critics::tracking_preview;

void check(bool condition, const char * message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

int main()
{
  const std::vector<Point> line{{-1, 0}, {0, 0}, {0, 0}, {2, 0}};
  const Point goal{5, 0};
  const Point origin{0, 0};
  const auto center = straight_preview(line, origin, 0, goal, 1.8);
  check(center.active && center.score(0.4, 0) == 0, "straight steering");
  check(center.score(0.4, -0.1) == center.score(0.4, 0.1), "symmetric penalty");
  const auto left = straight_preview(line, {0, .2}, 0, goal, 1.8);
  check(left.active && left.score(.4, -.05) < left.score(.4, .05), "correct toward the path");
  check(center.score(.4, .25, 0.) == center.score(.4, .25), "zero weight preserves scoring");
  check(center.score(.4, .25, 2.) == .375, "quadratic turn cost");
  check(center.score(.4, -.25, 2.) == center.score(.4, .25, 2.), "symmetric turn cost");
  check(center.score(.4, 0., 2.) == 0., "no cost for zero turn rate on centerline");
  check(left.score(.4, -.05, 2.) < left.score(.4, 0., 2.), "retain necessary small corrections");
  const auto rotated = straight_preview({{3, 5}, {3, 7}}, {2.8, 5}, std::acos(-1.) / 2, {3, 10}, 1.8);
  check(rotated.active && std::abs(rotated.curvature - left.curvature) < 1e-12, "frame invariance");
  check(!straight_preview(line, origin, .6, goal, 1.8).active, "large heading error");
  check(!straight_preview(line, origin, 0, {1., 0}, 1.8).active, "finish alignment");
  const auto bend = straight_preview({origin, {.9, 0}, {.9, 1}}, origin, 0, goal, 1.8);
  check(!bend.active && bend.score(.4, .25, 2.) == 0., "turn cost disabled on bends");
  check(!straight_preview({origin, origin}, origin, 0, goal, 1.8).active, "degenerate plan");
  const double invalid = std::numeric_limits<double>::quiet_NaN();
  const std::vector<Point> road{{0., 0.}, {5., 0.}};
  const Point offset{0., .16};
  const auto original = tracking_preview(road, offset, 0., goal, 1.8, false, .4);
  check(original.curvature == straight_preview(road, offset, 0., goal, 1.8).curvature,
    "off preserves the previous preview");
  const auto slow_october = tracking_preview(road, offset, 0., goal, 1.8, true, 0.);
  const auto middle_october = tracking_preview(road, offset, 0., goal, 1.8, true, .2);
  const auto cruise_october = tracking_preview(road, offset, 0., goal, 1.8, true, .4);
  check(slow_october.active && cruise_october.active, "October preview sees the straight leg");
  check(std::abs(middle_october.curvature + 2. * .16 / (1.5 * std::hypot(1.5, .16))) < 1e-12,
    "October steering uses the lookahead bearing and distance");
  check(std::abs(cruise_october.curvature + 2. * .16 / (1.8 * std::hypot(1.8, .16))) < 1e-12,
    "Cruise uses the longer corridor preview");
  check(std::abs(slow_october.curvature) > std::abs(cruise_october.curvature),
    "faster travel uses a longer lookahead");
  // Fused multiply-subtract can leave a rounding residual on ARM.
  check(cruise_october.score(.4, .4 * cruise_october.curvature) < 1e-12 &&
    cruise_october.score(.2, .2 * cruise_october.curvature) < 1e-12,
    "steering reference scales with candidate speed");
  check(!tracking_preview(road, offset, 0., goal, 1.8, true, invalid).active,
    "invalid feedback cannot activate October scoring");
  check(!tracking_preview(road, offset, 0., goal, 1.8, true, -.1).active,
    "reverse travel cannot activate October scoring");
  const std::vector<Point> bend_ahead{{0., 0.}, {1.25, 0.}, {1.25, 1.}};
  check(!tracking_preview(bend_ahead, origin, 0., goal, 1.8, true, 0.).active,
    "a short steering lookahead cannot hide a bend from the longer gate");
  check(!predicted_preview(cruise_october, road, {.36, .6}, 0., goal, 1.8, .15, true, .4).active,
    "prediction cannot re-enable the October preference off the path");
  const Point future{.36, .1};
  const auto disabled = predicted_preview(center, road, future, 0., goal, 1.8, 0.);
  check(disabled.score(.4, .12, .25) == center.score(.4, .12, .25), "original score");
  const auto aligned = predicted_preview(center, road, future, 0., goal, 1.8, .15);
  check(aligned.active && aligned.score(.4, -.03) < aligned.score(.4, .03), "future steering");
  const auto full = straight_preview(road, future, 0., goal, 1.8);
  const double weight = 1. - std::abs(full.curvature) / .15;
  check(std::abs(aligned.score(.4, .12, .25) - weight * full.score(.4, .12, .25)) < 1e-12,
    "fade both steering costs");
  check(!predicted_preview({}, road, future, 0., goal, 1.8, .15).active, "blocked at robot");
  check(!predicted_preview(center, road, {.36, .3}, 0., goal, 1.8, .15).active, "large correction");
  check(!predicted_preview(center, road, {4., 0.}, 0., goal, 1.8, .15).active, "near goal");
  check(!predicted_preview(center, road, {invalid, 0.}, 0., goal, 1.8, .15).active, "invalid pose");
  check(!predicted_preview(center, road, future, invalid, goal, 1.8, .15).active, "invalid yaw");
  check(!predicted_preview(center, road, future, 0., goal, 1.8, invalid).active, "invalid fade");
  check(!predicted_preview(center, {origin, {.9, 0}, {.9, 1}}, origin, 0., goal, 1.8, .15).active,
    "bend ahead");
  check(!straight_preview({origin, {invalid, 0}}, origin, 0, goal, 1.8).active, "invalid plan");
  check(clear_corridor(origin, 0, 1.8, .85, .1, [](double, double) {return 0;}), "free corridor");
  for (int cost : {1, 40, 253, 254, 255}) {
    check(!clear_corridor(origin, 0, 1.8, .85, .1, [cost](double x, double y) {
        return x > 1.4 && std::abs(y) < .1 ? cost : 0;
      }), "costly or unknown corridor");
  }
}
