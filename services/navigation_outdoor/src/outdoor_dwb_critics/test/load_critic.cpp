#include "dwb_core/trajectory_critic.hpp"
#include "dwb_core/trajectory_generator.hpp"
#include "nav2_core/controller.hpp"
#include "pluginlib/class_loader.hpp"

int main()
{
  pluginlib::ClassLoader<dwb_core::TrajectoryCritic> loader(
    "dwb_core", "dwb_core::TrajectoryCritic");
  const auto critic = loader.createSharedInstance("outdoor_dwb_critics::StraightPreviewCritic");
  pluginlib::ClassLoader<dwb_core::TrajectoryGenerator> generator_loader(
    "dwb_core", "dwb_core::TrajectoryGenerator");
  const auto generator = generator_loader.createSharedInstance(
    "outdoor_dwb_critics::DelayTrajectoryGenerator");
  pluginlib::ClassLoader<nav2_core::Controller> controller_loader(
    "nav2_core", "nav2_core::Controller");
  const auto controller = controller_loader.createSharedInstance(
    "outdoor_dwb_critics::DelayAwareDWBController");
  return critic && generator && controller ? 0 : 1;
}
