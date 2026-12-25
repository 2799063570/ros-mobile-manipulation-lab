#pragma once

#include <aubo_sorting_core/timeout_preview.hpp>
#include <aubo_sorting_core/trajectory_audit.hpp>
#include <aubo_sorting_core/payload_collision.hpp>
#include <moveit_msgs/DisplayTrajectory.h>
#include <moveit_msgs/GetCartesianPath.h>
#include <moveit_msgs/GetMotionPlan.h>
#include <functional>

namespace aubo_sorting_core {
// The only output is a display path. Zero audited samples means the stopped
// configuration already satisfies the goal. All invalid inputs fail closed.
inline unsigned planStoppedPath(const moveit::core::RobotModelConstPtr& model,
    const moveit_msgs::PlanningScene& msg, const sensor_msgs::JointState& sample,
    const TimeoutGoal& goal, const std::string& group_name, const std::string& tcp,
    double cartesian_step, double audit_step,
    const std::function<bool(moveit_msgs::GetCartesianPath&)>& cartesian,
    const std::function<bool(moveit_msgs::GetMotionPlan&)>& joint,
    moveit_msgs::DisplayTrajectory& display) {
  auto req = goal.request;
  const auto* group = model->getJointModelGroup(group_name);
  if (!group || req.group_name != group_name || req.goal_constraints.empty() ||
      sample.name.size() != sample.position.size() || sample.name.size() != group->getVariableCount() ||
      std::set<std::string>(sample.name.begin(), sample.name.end()) !=
          std::set<std::string>(group->getVariableNames().begin(), group->getVariableNames().end()) ||
      !std::all_of(sample.position.begin(), sample.position.end(), [](double q){ return std::isfinite(q); }))
    throw std::runtime_error("invalid stopped joints or goal");

  planning_scene::PlanningScene scene(model);
  if (msg.is_diff || !msg.robot_state.attached_collision_objects.empty() || payload::inWorld(msg) ||
      !scene.setPlanningSceneMsg(msg))
    throw std::runtime_error("missing full scene or payload still present");

  moveit::core::RobotState state(scene.getCurrentState());
  state.setVariablePositions(sample.name, sample.position);
  state.zeroVelocities();
  state.update();
  if (!state.satisfiesBounds() || !scene.isStateValid(state, req.path_constraints, "", false))
    throw std::runtime_error("invalid stopped state");
  req.start_state = moveit_msgs::RobotState();
  moveit::core::robotStateToRobotStateMsg(state, req.start_state);
  req.start_state.joint_state.header.stamp = sample.header.stamp;
  for (const auto& constraint : req.goal_constraints)
    if (scene.isStateConstrained(state, constraint)) {
      return 0;
    }

  // Only planning services. Never mutate the active MoveGroupInterface, submit
  // the interrupted trajectory, or mark the interrupted pick as successful.
  moveit_msgs::RobotTrajectory path;
  if (!goal.retreat.header.frame_id.empty()) {
    moveit_msgs::GetCartesianPath srv;
    srv.request.header.frame_id = goal.retreat.header.frame_id;
    srv.request.link_name = tcp;
    srv.request.start_state = req.start_state;
    srv.request.group_name = req.group_name;
    srv.request.waypoints.push_back(goal.retreat.pose);
    srv.request.max_step = cartesian_step;
    srv.request.avoid_collisions = true;
    if (!cartesian(srv) ||
        srv.response.error_code.val != moveit_msgs::MoveItErrorCodes::SUCCESS ||
        srv.response.fraction != 1.0)
      throw std::runtime_error("incomplete Cartesian retreat");
    path = std::move(srv.response.solution);
  } else {
    moveit_msgs::GetMotionPlan srv;
    req.allowed_planning_time = 1.5;
    req.num_planning_attempts = 1;
    srv.request.motion_plan_request = req;
    if (!joint(srv) ||
        srv.response.motion_plan_response.error_code.val != moveit_msgs::MoveItErrorCodes::SUCCESS)
      throw std::runtime_error("joint motion planning failed");
    path = std::move(srv.response.motion_plan_response.trajectory);
  }
  const auto& trajectory = path.joint_trajectory;
  if (trajectory.points.empty() || trajectory.points.front().positions.size() != trajectory.joint_names.size())
    throw std::runtime_error("missing first waypoint");
  const auto result = auditTrajectory(scene, req.start_state, path, group_name, audit_step,
                                      req.path_constraints, req.goal_constraints);
  if (!result.valid) throw std::runtime_error(result.reason);
  for (std::size_t i = 0; i < trajectory.joint_names.size(); ++i)
    if (std::abs(trajectory.points.front().positions[i] -
                 state.getVariablePosition(trajectory.joint_names[i])) > 0.001)
      throw std::runtime_error("path starts at a different configuration");
  display.model_id = model->getName();
  display.trajectory_start = req.start_state;
  display.trajectory.push_back(std::move(path));
  return result.samples;
}
}  // namespace aubo_sorting_core
