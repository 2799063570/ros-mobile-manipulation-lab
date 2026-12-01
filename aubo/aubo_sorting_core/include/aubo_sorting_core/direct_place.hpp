#pragma once

#include <moveit/planning_scene/planning_scene.h>
#include <geometry_msgs/PoseStamped.h>
#include <vector>

namespace aubo_sorting_core
{
struct DirectPlaceTarget
{
  std::size_t pose_index;
  std::vector<double> joints;
  double duration;
};

// Batch equivalent TCP poses against the same complete scene and start state.
bool selectDirectPlace(const planning_scene::PlanningScene& scene, const std::string& group,
                       const std::string& tip, const std::vector<geometry_msgs::PoseStamped>& poses,
                       double velocity_scale, double acceleration_scale, const std::vector<double>& jerk_limits,
                       DirectPlaceTarget& selected);
}
