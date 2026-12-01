#include <aubo_sorting_core/direct_place.hpp>
#include <tf2_eigen/tf2_eigen.h>
#include <algorithm>
#include <cmath>

namespace aubo_sorting_core
{
bool selectDirectPlace(const planning_scene::PlanningScene& scene, const std::string& group,
                       const std::string& tip, const std::vector<geometry_msgs::PoseStamped>& poses,
                       double velocity_scale, double acceleration_scale, const std::vector<double>& jerk_limits,
                       DirectPlaceTarget& selected)
{
  const auto& start = scene.getCurrentState();
  const auto* jmg = start.getJointModelGroup(group);
  if (!jmg || jerk_limits.size() != jmg->getVariableCount() || !start.satisfiesBounds() ||
      !scene.isStateValid(start, "") || !(velocity_scale > 0 && velocity_scale <= 1) ||
      !(acceleration_scale > 0 && acceleration_scale <= 1))
    return false;
  const auto& names = jmg->getVariableNames();
  std::vector<double> origin;
  start.copyJointGroupPositions(jmg, origin);
  std::vector<DirectPlaceTarget> targets;
  for (std::size_t i = 0; i < poses.size(); ++i)
  {
    if (!scene.knowsFrameTransform(poses[i].header.frame_id))
      continue;
    Eigen::Isometry3d pose;
    tf2::fromMsg(poses[i].pose, pose);
    moveit::core::RobotState goal(start);
    if (!goal.setFromIK(jmg, scene.getFrameTransform(poses[i].header.frame_id) * pose, tip, 0.2))
      continue;
    goal.update();
    if (!goal.satisfiesBounds() || !scene.isStateValid(goal, ""))
      continue;
    DirectPlaceTarget target{i, {}, .08};
    goal.copyJointGroupPositions(jmg, target.joints);
    for (std::size_t j = 0; j < names.size(); ++j)
    {
      const auto& bounds = start.getRobotModel()->getVariableBounds(names[j]);
      if (!(bounds.max_velocity_ > 0 && bounds.max_acceleration_ > 0 && jerk_limits[j] > 0))
        return false;
      const double delta = std::abs(target.joints[j] - origin[j]);
      target.duration = std::max({target.duration, 1.875 * delta / (velocity_scale * bounds.max_velocity_),
          std::sqrt(10.0 / std::sqrt(3.0) * delta / (acceleration_scale * bounds.max_acceleration_)),
          std::cbrt(60.0 * delta / jerk_limits[j])});
    }
    targets.push_back(target);
  }
  std::stable_sort(targets.begin(), targets.end(), [](const DirectPlaceTarget& a, const DirectPlaceTarget& b) {
    return a.duration < b.duration;
  });
  moveit::core::RobotState sample(start);
  std::vector<double> q(origin);
  for (const auto& target : targets)
  {
    double squared_distance = 0.;
    for (std::size_t j = 0; j < names.size(); ++j)
      squared_distance += std::pow(target.joints[j] - origin[j], 2);
    const int steps = std::max(1, static_cast<int>(std::ceil(std::sqrt(squared_distance) / .02)));
    bool clear = true;
    for (int k = 1; k < steps && clear; ++k)
    {
      for (std::size_t j = 0; j < names.size(); ++j)
        q[j] = origin[j] + (target.joints[j] - origin[j]) * k / steps;
      sample.setJointGroupPositions(jmg, q);
      sample.update();
      clear = scene.isStateValid(sample, "");
    }
    if (clear) { selected = target; return true; }
  }
  return false;
}
}
