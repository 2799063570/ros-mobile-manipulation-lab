#ifndef AUBO_SORTING_CORE_TRAJECTORY_AUDIT_HPP
#define AUBO_SORTING_CORE_TRAJECTORY_AUDIT_HPP
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/RobotTrajectory.h>
#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace aubo_sorting_core {
struct TrajectoryAudit {
  bool valid{false};
  std::string reason;
  unsigned int samples{0};
  int segment{-1};
  bool retryable_path{false};
  bool interior_collision{false};
};

// Check the whole robot against the frozen scene and its ACM, including self
// collisions and attached bodies. This is discrete geometric validation only.
inline TrajectoryAudit auditTrajectory(const planning_scene::PlanningScene& scene,
    const moveit_msgs::RobotState& start, const moveit_msgs::RobotTrajectory& trajectory,
    const std::string& group, double step,
    const moveit_msgs::Constraints& constraints = moveit_msgs::Constraints(),
    const std::vector<moveit_msgs::Constraints>& goals = {}) {
  TrajectoryAudit result;
  const auto* jmg = scene.getRobotModel()->getJointModelGroup(group);
  if (!jmg || !std::isfinite(step) || step <= 0.0 || step > 0.1) {
    result.reason = "invalid group or interpolation step (0,0.1] rad"; return result;
  }
  const auto& jt = trajectory.joint_trajectory;
  const auto& variables = jmg->getVariableNames();
  const std::set<std::string> names(jt.joint_names.begin(), jt.joint_names.end());
  if (jt.points.empty() || names.size() != jt.joint_names.size() ||
      names != std::set<std::string>(variables.begin(), variables.end()) ||
      !trajectory.multi_dof_joint_trajectory.points.empty()) {
    result.reason = "empty path, unexpected/duplicate joints or unsupported multi-DOF path"; return result;
  }
  // A full recorded start state is mandatory: do not silently replace a
  // missing historical arm configuration with the current live state.
  if (start.joint_state.name.size() != start.joint_state.position.size()) {
    result.reason = "malformed start state"; return result;
  }
  const std::set<std::string> start_names(start.joint_state.name.begin(), start.joint_state.name.end());
  if (start_names.size() != start.joint_state.name.size()) {
    result.reason = "duplicate start-state joints"; return result;
  }
  for (const auto& name : variables) if (!start_names.count(name)) {
    result.reason = "recorded start state is missing group joints"; return result;
  }
  for (double q : start.joint_state.position) if (!std::isfinite(q)) {
    result.reason = "nonfinite start state"; return result;
  }
  moveit::core::RobotState state(scene.getCurrentState());
  // The frozen scene is authoritative for attached bodies. A joint-only
  // current-state monitor must not erase carried geometry during conversion.
  if (!moveit::core::robotStateMsgToRobotState(start, state, false)) {
    result.reason = "cannot convert recorded start state"; return result;
  }
  state.update();
  auto check = [&](std::size_t k, std::size_t n) {
    ++result.samples;
    const bool bounded=state.satisfiesBounds();
    // Keep the full-robot predicate. Only request contacts for a rejected state.
    if (bounded && scene.isStateValid(state, constraints, "", false)) return true;
    const bool start_sample=result.segment<0;
    const bool endpoint=!start_sample && static_cast<std::size_t>(result.segment)+1==jt.points.size() && k==n;
    const bool interior=result.segment>0 && !endpoint;
    std::ostringstream why;
    why << (start_sample ? "invalid start" : endpoint ? "invalid endpoint" : "invalid path")
        << " sample=" << result.samples << " segment=" << result.segment << " step=" << k << "/" << n;
    if (!bounded) {
      why << " joint bounds";
      for (const auto* joint : scene.getRobotModel()->getActiveJointModels()) {
        if (state.satisfiesBounds(joint)) continue;
        for (const auto& name : joint->getVariableNames()) {
          const auto& bounds=scene.getRobotModel()->getVariableBounds(name);
          why << " " << name << "=" << state.getVariablePosition(name)
              << " limits=[" << bounds.min_position_ << "," << bounds.max_position_ << "]";
        }
      }
    } else {
      collision_detection::CollisionRequest request;
      request.contacts=true;
      request.max_contacts=4;
      collision_detection::CollisionResult collisions;
      scene.checkCollision(request,collisions,state);
      if (collisions.collision) {
        why << " collision";
        for (const auto& contact : collisions.contacts)
          why << " [" << contact.first.first << " / " << contact.first.second << "]";
        result.interior_collision=interior;
        result.retryable_path=interior;
      } else if (!scene.isStateFeasible(state)) {
        why << " infeasible state";
      } else if (!scene.isStateConstrained(state,constraints)) {
        why << " path constraint";
        for (const auto& c : constraints.joint_constraints)
          if (scene.getRobotModel()->hasJointModel(c.joint_name) &&
              scene.getRobotModel()->getJointModel(c.joint_name)->getVariableCount()==1)
            why << " " << c.joint_name << "=" << state.getJointPositions(c.joint_name)[0]
                << " requested=[" << c.position-c.tolerance_below << "," << c.position+c.tolerance_above << "]";
        result.retryable_path=interior;
      } else {
        why << " state validity check failed";
      }
    }
    result.reason=why.str();
    return false;
  };
  if (!check(0,0)) return result;
  std::vector<double> previous;
  for (const auto& name : jt.joint_names) previous.push_back(state.getVariablePosition(name));
  for (std::size_t i = 0; i < jt.points.size(); ++i) {
    result.segment = static_cast<int>(i);
    const auto& q = jt.points[i].positions;
    if (q.size() != previous.size()) { result.reason = "wrong point dimension"; return result; }
    double squared = 0.0;
    for (std::size_t j = 0; j < q.size(); ++j) {
      if (!std::isfinite(q[j])) { result.reason = "nonfinite point"; return result; }
      squared += (q[j]-previous[j])*(q[j]-previous[j]);
    }
    const double count = std::ceil(std::sqrt(squared)/step);
    if (!std::isfinite(count) || count > 1000000.0 || result.samples + count > 1000000.0) {
      result.reason = "audit sample limit exceeded"; return result;
    }
    const std::size_t n = std::max<std::size_t>(1, static_cast<std::size_t>(count));
    for (std::size_t k = 1; k <= n; ++k) {
      for (std::size_t j = 0; j < q.size(); ++j)
        state.setVariablePosition(jt.joint_names[j], previous[j] + (q[j]-previous[j])*k/n);
      state.update();
      if (!check(k,n)) return result;
    }
    previous = q;
  }
  if (!goals.empty()) {
    bool goal_valid = false;
    for (const auto& goal : goals) goal_valid = goal_valid || scene.isStateConstrained(state, goal);
    if (!goal_valid) { result.reason = "final state violates every goal constraint"; return result; }
  }
  result.valid = true; result.reason = "valid in supplied frozen scene and ACM";
  result.segment = -1; return result;
}
}  // namespace aubo_sorting_core
#endif
