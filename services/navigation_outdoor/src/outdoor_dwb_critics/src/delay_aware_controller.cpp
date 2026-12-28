#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "dwb_core/dwb_local_planner.hpp"
#include "dwb_plugins/standard_traj_generator.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "steering_prediction.hpp"
#include "straight_preview.hpp"

namespace outdoor_dwb_critics
{
class DelayTrajectoryGenerator : public dwb_plugins::StandardTrajectoryGenerator
{
public:
  void initialize(
    const nav2_util::LifecycleNode::SharedPtr & node, const std::string & name) override
  {
    StandardTrajectoryGenerator::initialize(node, name);
    const auto prefix = name + ".";
    const auto number = [&](const std::string & key, double fallback) {
      if (!node->has_parameter(prefix + key)) {
        node->declare_parameter(prefix + key, rclcpp::ParameterValue(fallback));
      }
      return node->get_parameter(prefix + key).as_double();
    };
    delay_ = number("steering_delay_s", 0.0);
    response_time_ = number("steering_response_time_s", 0.2);
    gain_ = number("steering_gain", 0.95);
    if (!(delay_ >= 0.0 && delay_ <= 1.5) ||
      !(response_time_ >= 0.02 && response_time_ <= 1.0) ||
      !(gain_ > 0.0 && gain_ <= 2.0))
    {
      throw std::invalid_argument("Invalid DWB steering delay, response time, or gain");
    }
    if (delay_ == 0.0) {
      return;
    }
    const auto topic = prefix + "steering_command_history_topic";
    if (!node->has_parameter(topic)) {
      node->declare_parameter(
        topic, rclcpp::ParameterValue(std::string("/navigation/controller_command")));
    }
    clock_ = node->get_clock();
    const auto history = history_;
    subscription_ = node->create_subscription<geometry_msgs::msg::Twist>(
      node->get_parameter(topic).as_string(), rclcpp::QoS(1),
      [history, clock = clock_, delay = delay_](const geometry_msgs::msg::Twist::SharedPtr message) {
        const double now = clock->now().seconds();
        std::lock_guard<std::mutex> lock(history->mutex);
        auto & commands = history->commands;
        if (!commands.empty() && now <= commands.back().time) {
          commands.clear();
        }
        if (!std::isfinite(message->angular.z)) {
          commands.clear();
          return;
        }
        commands.push_back({now, message->angular.z});
        while (commands.size() > 1 &&
          (commands.size() > 256 || commands[1].time <= now - delay))
        {
          commands.pop_front();
        }
      });
  }

  bool enabled() const {return delay_ > 0.0;}

  const SteeringState * predicted_state() const
  {
    return prefix_.size() < 2 ? nullptr : &prefix_.back().state;
  }

  void prepare(
    bool clear_straight, const geometry_msgs::msg::Pose2D & pose,
    const nav_2d_msgs::msg::Twist2D & velocity)
  {
    prefix_.clear();
    if (!enabled() || !clear_straight || !std::isfinite(velocity.x) ||
      !std::isfinite(velocity.theta))
    {
      return;
    }
    std::lock_guard<std::mutex> lock(history_->mutex);
    prefix_ = predict_steering(
      {pose.x, pose.y, pose.theta, velocity.theta}, velocity.x, history_->commands,
      clock_->now().seconds(), delay_, response_time_, gain_);
  }

  void clear_history()
  {
    std::lock_guard<std::mutex> lock(history_->mutex);
    history_->commands.clear();
  }

  dwb_msgs::msg::Trajectory2D generateTrajectory(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D & velocity,
    const nav_2d_msgs::msg::Twist2D & command) override
  {
    if (prefix_.size() < 2) {
      return StandardTrajectoryGenerator::generateTrajectory(pose, velocity, command);
    }
    const auto & last = prefix_.back();
    auto next_velocity = velocity;
    next_velocity.theta = last.state.turn_rate;
    auto trajectory = StandardTrajectoryGenerator::generateTrajectory(
      pose_message(last.state), next_velocity, command);
    const auto shift = rclcpp::Duration::from_seconds(last.elapsed);
    for (auto & offset : trajectory.time_offsets) {
      offset = rclcpp::Duration(offset) + shift;
    }
    std::vector<geometry_msgs::msg::Pose2D> prefix_poses;
    std::vector<builtin_interfaces::msg::Duration> prefix_times;
    for (auto it = prefix_.begin(); it != std::prev(prefix_.end()); ++it) {
      prefix_poses.push_back(pose_message(it->state));
      prefix_times.push_back(rclcpp::Duration::from_seconds(it->elapsed));
    }
    trajectory.poses.insert(trajectory.poses.begin(), prefix_poses.begin(), prefix_poses.end());
    trajectory.time_offsets.insert(
      trajectory.time_offsets.begin(), prefix_times.begin(), prefix_times.end());
    return trajectory;
  }

private:
  static geometry_msgs::msg::Pose2D pose_message(const SteeringState & state)
  {
    geometry_msgs::msg::Pose2D pose;
    pose.x = state.x;
    pose.y = state.y;
    pose.theta = state.yaw;
    return pose;
  }

  double delay_{0.0}, response_time_{0.2}, gain_{0.95};
  struct History
  {
    std::mutex mutex;
    std::deque<TurnCommand> commands;
  };
  std::shared_ptr<History> history_{std::make_shared<History>()};
  std::vector<TimedSteeringState> prefix_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

class DelayAwareDWBController : public dwb_core::DWBLocalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    DWBLocalPlanner::configure(parent, name, tf, costmap);
    pose_trace_ = parent.lock()->create_publisher<nav_2d_msgs::msg::Pose2DStamped>(
      "/experiment/controller_pose", rclcpp::SensorDataQoS());
    generator_ = dynamic_cast<DelayTrajectoryGenerator *>(traj_generator_.get());
    if (!generator_) {
      throw std::invalid_argument(
              "DelayAwareDWBController requires outdoor_dwb_critics::DelayTrajectoryGenerator");
    }
  }

  void activate() override
  {
    pose_trace_->on_activate();
    generator_->clear_history();
    DWBLocalPlanner::activate();
  }

  void deactivate() override
  {
    pose_trace_->on_deactivate();
    DWBLocalPlanner::deactivate();
  }

  void cleanup() override
  {
    pose_trace_.reset();
    generator_ = nullptr;
    plan_.clear();
    DWBLocalPlanner::cleanup();
  }

protected:
  nav_2d_msgs::msg::Path2D transformGlobalPlan(
    const nav_2d_msgs::msg::Pose2DStamped & pose) override
  {
    if (pose_trace_ && pose_trace_->get_subscription_count()) {
      try {
        pose_trace_->publish(pose);
      } catch (const std::exception &) {
        // Recording is optional.
      }
    }
    auto plan = DWBLocalPlanner::transformGlobalPlan(pose);
    plan_.clear();
    if (generator_->enabled() && plan.header.frame_id == costmap_ros_->getGlobalFrameID()) {
      for (const auto & point : plan.poses) {
        plan_.push_back({point.x, point.y});
      }
    }
    return plan;
  }

  dwb_msgs::msg::TrajectoryScore coreScoringAlgorithm(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D velocity,
    std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> & results) override
  {
    const Point robot{pose.x, pose.y};
    constexpr double lookahead = 1.8;
    bool clear_straight = false;
    if (!plan_.empty() && straight_preview(plan_, robot, pose.theta, plan_.back(), lookahead).active) {
      // The base DWB controller holds the costmap mutex during scoring.
      auto * map = costmap_ros_->getCostmap();
      clear_straight = clear_corridor(
        robot, pose.theta, lookahead, 0.85, map->getResolution(),
        [map](double x, double y) {
          unsigned int mx, my;
          return map->worldToMap(x, y, mx, my) ?
            map->getCost(mx, my) : nav2_costmap_2d::NO_INFORMATION;
        });
    }
    generator_->prepare(clear_straight, pose, velocity);
    if (const auto * predicted = generator_->predicted_state()) {
      for (const auto & critic : critics_) {
        if (auto * consumer = dynamic_cast<SteeringPredictionConsumer *>(critic.get())) {
          consumer->apply_prediction(*predicted);
        }
      }
    }
    return DWBLocalPlanner::coreScoringAlgorithm(pose, velocity, results);
  }

private:
  rclcpp_lifecycle::LifecyclePublisher<nav_2d_msgs::msg::Pose2DStamped>::SharedPtr pose_trace_;
  DelayTrajectoryGenerator * generator_{nullptr};  // Owned by DWBLocalPlanner.
  std::vector<Point> plan_;
};
}  // namespace outdoor_dwb_critics

PLUGINLIB_EXPORT_CLASS(outdoor_dwb_critics::DelayTrajectoryGenerator, dwb_core::TrajectoryGenerator)
PLUGINLIB_EXPORT_CLASS(outdoor_dwb_critics::DelayAwareDWBController, nav2_core::Controller)
