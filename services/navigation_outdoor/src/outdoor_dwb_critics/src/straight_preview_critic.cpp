#include <stdexcept>
#include <string>

#include "dwb_core/trajectory_critic.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "steering_prediction.hpp"
#include "straight_preview.hpp"

namespace outdoor_dwb_critics
{
class StraightPreviewCritic : public dwb_core::TrajectoryCritic, public SteeringPredictionConsumer
{
public:
  void onInit() override
  {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("StraightPreview requires a controller node");
    }
    const auto prefix = dwb_plugin_name_ + "." + name_ + ".";
    auto parameter = [&](const std::string & key, double fallback) {
      if (!node->has_parameter(prefix + key)) {
        node->declare_parameter(prefix + key, rclcpp::ParameterValue(fallback));
      }
      return node->get_parameter(prefix + key).as_double();
    };
    const auto october_parameter = prefix + "october_tracking";
    if (!node->has_parameter(october_parameter)) {
      node->declare_parameter(october_parameter, rclcpp::ParameterValue(false));
    }
    october_tracking_ = node->get_parameter(october_parameter).as_bool();
    lookahead_ = parameter("lookahead_m", 1.8);
    half_width_ = parameter("corridor_half_width_m", 0.85);
    angular_velocity_weight_ = parameter("angular_velocity_weight", 0.0);
    fade_curvature_ = parameter("prediction_fade_curvature_per_m", 0.0);
    if (!std::isfinite(fade_curvature_) || fade_curvature_ < 0.0) {
      throw std::invalid_argument(
              "StraightPreview prediction_fade_curvature_per_m must be finite and nonnegative");
    }
    if (!std::isfinite(angular_velocity_weight_) || angular_velocity_weight_ < 0.0) {
      throw std::invalid_argument(
              "StraightPreview angular_velocity_weight must be finite and nonnegative");
    }
    if (!(lookahead_ >= 1.0 && lookahead_ <= 3.0) ||
      !(half_width_ > 0.0 && half_width_ <= 2.0) || !std::isfinite(scale_) || scale_ < 0.0)
    {
      throw std::invalid_argument("Invalid StraightPreview distance, corridor width or scale");
    }
  }

  void reset() override {preview_ = {};}

  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D & velocity,
    const geometry_msgs::msg::Pose2D & goal, const nav_2d_msgs::msg::Path2D & plan) override
  {
    reset();
    if (scale_ == 0.0 || plan.header.frame_id != costmap_ros_->getGlobalFrameID()) {
      return true;
    }
    path_.clear();
    for (const auto & p : plan.poses) {
      path_.push_back({p.x, p.y});
    }
    const Point robot{pose.x, pose.y};
    goal_ = {goal.x, goal.y};
    forward_speed_ = velocity.x;
    const auto candidate = tracking_preview(
      path_, robot, pose.theta, goal_, lookahead_, october_tracking_, forward_speed_);
    if (candidate.active && corridor_clear(robot, pose.theta)) {
      preview_ = candidate;
    }
    return true;
  }

  void apply_prediction(const SteeringState & state) override
  {
    const Point robot{state.x, state.y};
    preview_ = predicted_preview(
      preview_, path_, robot, state.yaw, goal_, lookahead_, fade_curvature_,
      october_tracking_, forward_speed_);
    if (preview_.active && fade_curvature_ > 0.0 && !corridor_clear(robot, state.yaw)) {
      preview_ = {};
    }
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    return preview_.score(
      trajectory.velocity.x, trajectory.velocity.theta, angular_velocity_weight_);
  }

private:
  // Humble DWB holds the local costmap lock across prepare and core scoring.
  bool corridor_clear(Point robot, double yaw) const
  {
    const auto * map = costmap_ros_->getCostmap();
    return clear_corridor(
      robot, yaw, lookahead_, half_width_, map->getResolution(),
      [map](double x, double y) -> unsigned char {
        unsigned int mx, my;
        return map->worldToMap(x, y, mx, my) ?
          map->getCost(mx, my) : nav2_costmap_2d::NO_INFORMATION;
      });
  }

  bool october_tracking_{false};
  double forward_speed_{0.0};
  double lookahead_{1.8};
  double half_width_{0.85};
  double angular_velocity_weight_{0.0};
  double fade_curvature_{0.0};
  Point goal_{};
  std::vector<Point> path_;
  Preview preview_;
};
}  // namespace outdoor_dwb_critics

PLUGINLIB_EXPORT_CLASS(outdoor_dwb_critics::StraightPreviewCritic, dwb_core::TrajectoryCritic)
