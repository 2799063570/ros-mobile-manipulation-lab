#include <aubo_sorting_core/sorting_task.hpp>
#include "task_utils.hpp"
#include "cartesian_timing.hpp"
#include <aubo_sorting_core/height_recovery.hpp>
#include <actionlib_msgs/GoalStatus.h>
#include <inspire_gripper/move_max.h>
#include <inspire_gripper/move_min.h>
#include <inspire_gripper/move_minhold.h>
#include <inspire_gripper/set_es.h>
#include <inspire_gripper/get_grip_state.h>
#include <inspire_gripper/get_openlimit.h>
#include <inspire_gripper/get_copen.h>
#include <control_msgs/JointTolerance.h>
#include <moveit_msgs/Constraints.h>
#include <moveit_msgs/GetPositionIK.h>
#include <moveit_msgs/JointConstraint.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <tf/transform_datatypes.h>
#include <moveit_msgs/GetPlanningScene.h>
#include <aubo_sorting_core/direct_place.hpp>
#include <aubo_sorting_core/transfer_choice.hpp>
#include <trajectory_msgs/JointTrajectoryPoint.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <sstream>

namespace aubo_sorting_core
{
using detail::wallSleep;

geometry_msgs::PoseStamped SortingTask::makePose(double x, double y, double z) const
{
  geometry_msgs::PoseStamped pose;
  pose.header.stamp = ros::Time::now();
  pose.header.frame_id = target_frame_;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = z;
  tf::Quaternion quaternion;
  quaternion.setRPY(grasp_rpy_[0], grasp_rpy_[1], grasp_rpy_[2] + active_grasp_angle_);
  tf::quaternionTFToMsg(quaternion, pose.pose.orientation);
  return pose;
}

bool SortingTask::xyInTargetFrame(const std::string& source_frame,
                                       const std::vector<double>& xy, double& x, double& y)
{
  if (source_frame == target_frame_)
  {
    x = xy[0];
    y = xy[1];
    return true;
  }
  geometry_msgs::PoseStamped source;
  source.header.frame_id = source_frame;
  source.header.stamp = ros::Time(0);
  source.pose.position.x = xy[0];
  source.pose.position.y = xy[1];
  source.pose.orientation.w = 1.0;
  try
  {
    tf_listener_.waitForTransform(target_frame_, source_frame, ros::Time(0),
                                  ros::Duration(scene_update_timeout_));
    geometry_msgs::PoseStamped target;
    tf_listener_.transformPose(target_frame_, source, target);
    x = target.pose.position.x;
    y = target.pose.position.y;
    return true;
  }
  catch (const tf::TransformException& error)
  {
    ROS_ERROR("Cannot transform place target from %s to %s: %s", source_frame.c_str(),
              target_frame_.c_str(), error.what());
    return false;
  }
}

bool SortingTask::usesNativeNsg() const
{
  if (!planning_service_.empty())
    return false;
  const auto& pipeline = arm_->getPlanningPipelineId();
  return (pipeline.empty() ? arm_->getDefaultPlanningPipelineId() : pipeline) == "nsg";
}

bool SortingTask::executeNsg(const moveit_msgs::RobotTrajectory& trajectory)
{
  if (!nsg_execution_client_)
  {
    std::string action_name;
    if (!nh_.getParam("/move_group/nsg_execute_action", action_name) || action_name.empty())
    {
      ROS_ERROR("MoveGroup has no NSG validated execution action configured");
      return false;
    }
    nsg_execution_client_.reset(
        new actionlib::SimpleActionClient<moveit_msgs::ExecuteTrajectoryAction>(action_name, true));
  }
  auto& client = *nsg_execution_client_;
  const auto deadline = ros::WallTime::now() + ros::WallDuration(2.0);
  while (ros::ok() && !stop_requested_.load() && !client.isServerConnected() &&
         ros::WallTime::now() < deadline)
    ros::WallDuration(0.01).sleep();
  if (!ros::ok() || stop_requested_.load())
    return false;
  if (!client.isServerConnected())
  {
    ROS_ERROR("NSG validated execution action unavailable");
    return false;
  }
  moveit_msgs::ExecuteTrajectoryGoal goal;
  goal.trajectory = trajectory;
  const double duration = trajectory.joint_trajectory.points.back().time_from_start.toSec();
  const auto execution_deadline = ros::WallTime::now() + ros::WallDuration(2.0 * duration + 30.0);
  client.sendGoal(goal);
  while (ros::ok() && !stop_requested_.load() && client.isServerConnected() &&
         !client.getState().isDone() && ros::WallTime::now() < execution_deadline)
    ros::WallDuration(0.01).sleep();
  if (!ros::ok() || stop_requested_.load() || !client.getState().isDone())
  {
    client.cancelGoal();
    if (!stop_requested_.load() && ros::ok())
      ROS_ERROR("NSG validated execution timed out or lost its action server");
    return false;
  }
  const auto result = client.getResult();
  const bool success = client.getState() == actionlib::SimpleClientGoalState::SUCCEEDED &&
      result && result->error_code.val == moveit_msgs::MoveItErrorCodes::SUCCESS;
  if (!success)
    ROS_ERROR_STREAM("NSG validated execution failed: " << client.getState().getText());
  return success;
}

bool SortingTask::moveToPreplace(double x, double y, double z, const std::string& category)
{
  const auto pose = makePose(x, y, z);
  const std::string description = category + " pre-place";
  if (!usesNativeNsg() || std::find(symmetric_place_classes_.begin(), symmetric_place_classes_.end(), category) ==
      symmetric_place_classes_.end())
    return moveToPose(pose, description, false, true);
  if (stop_requested_.load()) return false;
  DirectPlaceTarget chosen;
  const bool found = runExperimentStage("ik", description, [&]() {
    moveit_msgs::GetPlanningScene srv;
    srv.request.components.components = 1023;
    auto client = nh_.serviceClient<moveit_msgs::GetPlanningScene>("/get_planning_scene");
    planning_scene::PlanningScene scene(arm_->getRobotModel());
    if (!client.call(srv) || srv.response.scene.is_diff || !scene.setPlanningSceneMsg(srv.response.scene))
      return false;
    auto alternative = pose;
    tf::Quaternion orientation;
    tf::quaternionMsgToTF(pose.pose.orientation, orientation);
    tf::quaternionTFToMsg(tf::createQuaternionFromYaw(std::acos(-1.0)) * orientation, alternative.pose.orientation);
    const auto* group = scene.getRobotModel()->getJointModelGroup(group_name_);
    if (!group) return false;
    std::vector<double> jerk;
    const double scale = nh_.param("/nsg_moveit_backend/jerk_scale", .5);
    for (const auto& name : group->getVariableNames())
    {
      double limit;
      if (!nh_.getParam("/ruckig/" + name + "/jerk_limit", limit)) return false;
      jerk.push_back(scale * limit);
    }
    return selectDirectPlace(scene, group_name_, end_effector_link_, {pose, alternative},
        std::min(velocity_scaling_, nh_.param("/nsg_moveit_backend/velocity_scale", .5)),
        std::min(acceleration_scaling_, nh_.param("/nsg_moveit_backend/acceleration_scale", .5)), jerk, chosen);
  });
  if (stop_requested_.load()) return false;
  if (!found) return moveToPose(pose, description);
  if (!arm_->setJointValueTarget(chosen.joints)) return false;
  ROS_INFO("NSG symmetric pre-place: branch %zu, estimated direct duration %.3f s", chosen.pose_index, chosen.duration);
  if (!planAndExecute(description)) return false;
  // Keep the selected orientation during Cartesian descent and retreat.
  if (chosen.pose_index == 1) active_grasp_angle_ += std::acos(-1.0);
  return true;
}

bool SortingTask::moveToPose(const geometry_msgs::PoseStamped& pose,
                                  const std::string& description,
                                  bool constrain_pregrasp_wrist1, bool preplace)
{
  if (stop_requested_.load())
    return false;
  const bool constrain_wrist1 = constrain_pregrasp_wrist1 && pregrasp_wrist1_limit_ > 0.0;
  const bool nsg = usesNativeNsg();
  const std::string saved_pipeline = arm_->getPlanningPipelineId();
  const std::string saved_planner = arm_->getPlannerId();
  const auto restore_planner = [&](void*) {
    arm_->setPlanningPipelineId(saved_pipeline);
    arm_->setPlannerId(saved_planner);
  };
  std::unique_ptr<void, decltype(restore_planner)> planner_guard(
      nsg && constrain_wrist1 ? this : nullptr, restore_planner);
  if (planner_guard)
  {
    // Pre-grasp needs a wrist bound across the full path.
    arm_->setPlanningPipelineId("ompl");
    arm_->setPlannerId("");
  }
  if (constrain_wrist1)
  {
    // 同一 TCP 位姿存在 wrist1≈0 和 wrist1≈±π 两组逆解；只在预抓取阶段排除翻腕分支。
    // 观察位也必须位于这个范围内，否则 MoveIt 的路径约束会使规划失败。
    moveit_msgs::Constraints constraints;
    moveit_msgs::JointConstraint wrist;
    wrist.joint_name = "wrist1_joint";
    wrist.position = 0.0;
    wrist.tolerance_above = pregrasp_wrist1_limit_;
    wrist.tolerance_below = pregrasp_wrist1_limit_;
    wrist.weight = 1.0;
    constraints.joint_constraints.push_back(wrist);
    arm_->setPathConstraints(constraints);
  }
  const auto clear_constraints = [this](void*) { arm_->clearPathConstraints(); };
  std::unique_ptr<void, decltype(clear_constraints)> constraint_guard(
      constrain_wrist1 ? this : nullptr, clear_constraints);
  ROS_INFO_STREAM("Planning arm to " << description << " in " << pose.header.frame_id
                  << " at [" << pose.pose.position.x << ", " << pose.pose.position.y
                  << ", " << pose.pose.position.z << "]");
  if (nsg && !constrain_wrist1)
  {
    const bool solved = runExperimentStage("ik", description, [&]() {
      return setSeededIkTarget(pose, moveit_msgs::Constraints(), 0.2);
    });
    if (!solved || stop_requested_.load())
    {
      setFailure("PLANNING_FAILED", description + ": collision-aware TCP IK failed or cancelled");
      return false;
    }
  }
  else
  {
    if (!arm_->setPoseTarget(pose, end_effector_link_)) {
      setFailure("PLANNING_FAILED", description + ": invalid TCP goal");
      return false;
    }
  }
  const bool transfer = !nsg && planning_service_.empty() && (constrain_pregrasp_wrist1 || preplace);
  return planAndExecute(description, constrain_wrist1 ? pregrasp_wrist1_limit_ : 0.0,
                        transfer ? &pose : nullptr) && !stop_requested_.load();
}

bool SortingTask::setSeededIkTarget(const geometry_msgs::PoseStamped& pose,
                                     const moveit_msgs::Constraints& constraints, double timeout)
{
  const auto current = arm_->getCurrentState(2.0);
  if (!current || stop_requested_.load()) return false;
  moveit_msgs::GetPositionIK ik;
  auto& request = ik.request.ik_request;
  request.group_name = group_name_;
  request.ik_link_name = end_effector_link_;
  request.pose_stamped = pose;
  request.constraints = constraints;
  request.avoid_collisions = true;
  request.timeout = ros::Duration(timeout);
  moveit::core::robotStateToRobotStateMsg(*current, request.robot_state, false);
  request.robot_state.is_diff = true;  // Inherit attached bodies from the scene.
  auto client = nh_.serviceClient<moveit_msgs::GetPositionIK>("/compute_ik");
  if (!client.call(ik) || ik.response.error_code.val != moveit_msgs::MoveItErrorCodes::SUCCESS ||
      stop_requested_.load()) return false;
  const auto& solution = ik.response.solution.joint_state;
  if (solution.name.size() != solution.position.size()) return false;
  std::map<std::string, double> target;
  for (const auto& name : arm_->getActiveJoints()) {
    const auto found = std::find(solution.name.begin(), solution.name.end(), name);
    if (found == solution.name.end()) return false;
    const double value = solution.position[std::distance(solution.name.begin(), found)];
    if (!std::isfinite(value)) return false;
    target.emplace(name, value);
  }
  return !target.empty() && arm_->setJointValueTarget(target);
}

bool SortingTask::planAndExecuteImpl(const std::string& description, double wrist1_limit,
                                     const geometry_msgs::PoseStamped* transfer_goal)
{
  const auto started = ros::WallTime::now();
  const bool nsg = usesNativeNsg();
  arm_->setStartStateToCurrentState();
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  moveit_msgs::MotionPlanRequest request;
  arm_->constructMotionPlanRequest(request);
  const bool planned = runExperimentStage("planning", description, [&]() {
    if (planning_service_.empty())
      return arm_->plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS;
    return externalPlan(request, plan);
  });
  if (!planned ||
      plan.trajectory_.joint_trajectory.points.empty())
  {
    arm_->stop();
    arm_->clearPoseTargets();
    setFailure("PLANNING_FAILED", description);
    return false;
  }
  const auto& original = plan.trajectory_.joint_trajectory;
  if (!transfer::wristWithinLimit(original, wrist1_limit)) {
    arm_->stop();
    arm_->clearPoseTargets();
    setFailure("PLANNING_FAILED", description + " violates pre-grasp wrist1 limit");
    return false;
  }

  // Long moves can be caused by an IK branch change even when the TCP moves
  // very little. Keep the original as a fallback until a faster plan passes
  // the same full scene audit. Never retry once execution has started.
  const double original_s = original.points.back().time_from_start.toSec();
  // Single-pipeline MoveIt launches expose planning_plugin without a default pipeline ID.
  const auto selected = arm_->getPlanningPipelineId();
  const auto pipeline = selected.empty() ? arm_->getDefaultPlanningPipelineId() : selected;
  const bool ompl = planning_service_.empty() && (pipeline == "ompl" ||
      (pipeline.empty() && nh_.param<std::string>("/move_group/planning_plugin", "") == "ompl_interface/OMPLPlanner"));
  const bool compare = transfer_goal && ompl && optimize_transfers_ && revalidate_trajectories_ &&
      original_s >= 8.0 && request.goal_constraints.size() == 1 &&
      !request.goal_constraints.front().position_constraints.empty() &&
      !request.goal_constraints.front().orientation_constraints.empty();
  moveit::planning_interface::MoveGroupInterface::Plan alternative;
  bool prefer_alternative = false;
  const char* reason = "ik_failed";
  double search_s = 0.0, candidate_s = 0.0;
  if (compare && !stop_requested_.load() && ros::ok()) {
    const auto search_start = std::chrono::steady_clock::now();
    const double budget = arm_->getPlanningTime();
    const auto restore = [&](void*) {
      arm_->setPlanningTime(budget);
      arm_->setPoseTarget(*transfer_goal, end_effector_link_);
    };
    std::unique_ptr<void, decltype(restore)> guard(this, restore);
    if (setSeededIkTarget(*transfer_goal, request.path_constraints, 0.10) &&
        !stop_requested_.load() && ros::ok()) {
      reason = "planning_failed";
      arm_->setPlanningTime(std::min(0.5, budget));
      if (arm_->plan(alternative) == moveit::planning_interface::MoveItErrorCode::SUCCESS &&
          !alternative.trajectory_.joint_trajectory.points.empty()) {
        reason = "cost_or_limits";
        candidate_s = alternative.trajectory_.joint_trajectory.points.back().time_from_start.toSec();
      }
    }
    search_s = std::chrono::duration<double>(std::chrono::steady_clock::now()-search_start).count();
    prefer_alternative = candidate_s > 0.0 && transfer::prefer(original,
        alternative.trajectory_.joint_trajectory, search_s, wrist1_limit);
  }
  if (stop_requested_.load() || !ros::ok()) { arm_->clearPoseTargets(); return false; }
  int replans=0;
  if (payload_pending_ || revalidate_trajectories_ || !planning_service_.empty()) {
    const bool approach = ompl && wrist1_limit>0 && !payload_pending_ &&
        !inspire_load_pending_ && !grasp_secured_.load();
    const bool carrying = ompl && transfer_goal && wrist1_limit==0 && payload_pending_ &&
        request.goal_constraints.size()==1 && !request.goal_constraints.front().position_constraints.empty() &&
        !request.goal_constraints.front().orientation_constraints.empty() &&
        use_payload_collision_ && gripper_backend_=="inspire" && inspire_load_pending_ &&
        grasp_secured_.load() && inspire_initial_opening_>=0;
    const int limit = approach ? pregrasp_audit_retries_ : carrying ? transfer_audit_retries_ : 0;
    auto ready = [&](const char* stage) {
      if (stop_requested_.load() || feedback_fault_.load() || !ros::ok()) return false;
      return carrying ? verifyInspireGrip(stage) : validateReservedTarget();
    };
    std::string rejected;
    while (!revalidatePlan(plan,request,replans==0 && prefer_alternative ? &alternative : nullptr,
                           replans<limit ? &rejected : nullptr)) {
      if (replans>=limit || rejected.empty() || !ready("before_transfer_replan")) {
        arm_->clearPoseTargets();
        return false;
      }
      ++replans;
      ROS_WARN_STREAM(description << " rejected before execution: " << rejected
                      << ". Replanning " << replans << "/" << limit);
      experimentEvent("audit_replan",carrying ? "PREPLACE" : "PREGRASP",rejected,"retry",0,0,0,
          [&](std::ostream& out) { out << ",\"retry\":" << replans; });
      arm_->setStartStateToCurrentState();
      moveit::planning_interface::MoveGroupInterface::Plan replacement;
      const bool ok=runExperimentStage("planning",description,[&]() {
        const auto saved = arm_->getPlannerId();
        const auto restore = [&](void*) { arm_->setPlannerId(saved); };
        std::unique_ptr<void, decltype(restore)> guard(carrying ? this : nullptr, restore);
        if (carrying) {
          // Use denser OMPL edge checks only for rejected transfers. First try
          // IK near the measured posture, then allow a different IK branch.
          arm_->setPlannerId("RRTConnectPayload");
          const bool seeded = replans==1 && setSeededIkTarget(*transfer_goal,request.path_constraints,0.1);
          if (!seeded && !arm_->setPoseTarget(*transfer_goal,end_effector_link_)) return false;
          ROS_INFO_STREAM("Pre-place replan " << replans << " RRTConnectPayload, goal="
                          << (seeded ? "seeded IK" : "original pose"));
        }
        return !stop_requested_.load() && !feedback_fault_.load() && ros::ok() &&
            arm_->plan(replacement)==moveit::planning_interface::MoveItErrorCode::SUCCESS;
      });
      if (!ok || replacement.trajectory_.joint_trajectory.points.empty() ||
          !transfer::wristWithinLimit(replacement.trajectory_.joint_trajectory,wrist1_limit)) {
        arm_->clearPoseTargets();
        if (!stop_requested_.load()) setFailure("PLANNING_FAILED",description+" replan failed or violated wrist1 limit");
        return false;
      }
      if (!carrying && !ready("after_replan")) {
        arm_->clearPoseTargets();
        return false;
      }
      // Re-fetch the scene, verify the carried box and audit against the original TCP goal.
      plan=std::move(replacement);
    }
    if (carrying && replans && !ready("after_transfer_replan")) {
      arm_->clearPoseTargets();
      return false;
    }
  }
  if (compare && replans==0) {
    const double selected_s = plan.trajectory_.joint_trajectory.points.back().time_from_start.toSec();
    const bool shortened = selected_s < original_s;
    if (prefer_alternative) reason = shortened ? "shorter" : "audit_rejected";
    ROS_INFO("Transfer %s: original %.3f s, selected %.3f s, extra planning %.3f s (%s)",
             description.c_str(), original_s, selected_s, search_s, reason);
    experimentEvent("transfer_choice", "planning", description, shortened ? "shorter" : "original",
                    search_s, 0, 0, [&](std::ostream& out) {
      out << ",\"reason\":\"" << reason << "\",\"original_s\":" << original_s
          << ",\"selected_s\":" << selected_s;
      if (candidate_s > 0) out << ",\"candidate_s\":" << candidate_s;
    });
  }
  recordPlan(plan);
  if (stop_requested_.load() || !ros::ok()) { arm_->clearPoseTargets(); return false; }
  const auto execute_started = ros::WallTime::now();
  const bool executed = runExperimentStage("execution", description, [&]() {
    if (nsg)
      return executeNsg(plan.trajectory_);
    // Named joint targets and wrist-constrained approaches only. Never retry
    // a Cartesian descent that fell back to joint planning.
    if (planning_service_.empty() && (wrist1_limit > 0 ||
        (request.goal_constraints.size() == 1 && !request.goal_constraints.front().joint_constraints.empty())))
      rememberGoal(description, request);
    return arm_->execute(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS;
  });
  preview_.finish(executed, ros::Time::now());
  if (nsg)
    ROS_INFO("NSG %s: planning %.3f s, trajectory %.3f s, live audit and execution %.3f s (%s)",
             description.c_str(), (execute_started - started).toSec(),
             plan.trajectory_.joint_trajectory.points.back().time_from_start.toSec(),
             (ros::WallTime::now() - execute_started).toSec(), executed ? "success" : "failed");
  arm_->stop();
  arm_->clearPoseTargets();
  const bool success = executed;
  if (!success && !stop_requested_.load())
    setFailure("EXECUTION_FAILED", description);
  return success;
}

bool SortingTask::moveNamed(const std::string& target)
{
  // 先判断这个目标是否已经在命名目标中
  // 判断当前关节值是否已经满足阈值
  // 设置目标为当前命名位置 
  if (target.empty())
    return true;
  if (stop_requested_.load())
    return false;
  const std::vector<std::string> names = arm_->getNamedTargets();// 获取所有命名目标
  if (std::find(names.begin(), names.end(), target) == names.end()) // 验证target是否在命名目标中
  {
    setFailure("CONFIGURATION_FAILED", "unknown named target '" + target + "'");
    return false;
  }
  const std::map<std::string, double> target_values = arm_->getNamedTargetValues(target);
  const std::vector<std::string> active_joints = arm_->getActiveJoints();
  const std::vector<double> current = arm_->getCurrentJointValues();
  std::map<std::string, double> current_values;// 当前关节值映射
  for (std::size_t index = 0; index < active_joints.size() && index < current.size(); ++index)
    current_values[active_joints[index]] = current[index];
  bool already_there = !target_values.empty();
  for (const auto& value : target_values)
  {
    const auto found = current_values.find(value.first);// 在当前关节值中查找目标关节
    if (found == current_values.end() || std::abs(found->second - value.second) > 1.0e-3) // 判断误差
    {
      already_there = false;
      break;
    }
  }
  if (already_there)
  {
    ROS_INFO_STREAM("Arm is already at named target " << target);
    return true;
  }
  ROS_INFO_STREAM("Moving arm to named target " << target);
  if (!arm_->setNamedTarget(target))
  {
    setFailure("CONFIGURATION_FAILED", "cannot select SRDF target '" + target + "'");
    return false;
  }
  return planAndExecute("named target '" + target + "'") && !stop_requested_.load();
}

bool SortingTask::cartesianToImpl(const geometry_msgs::PoseStamped& target_pose,
                                   const std::string& description, bool require_complete, bool released)
{
  if (stop_requested_.load())
    return false;
  const double required_fraction = require_complete ? 1.0 : minimum_cartesian_fraction_;
  std::vector<geometry_msgs::Pose> waypoints(1, target_pose.pose);
  moveit_msgs::RobotTrajectory trajectory;
  auto compute_path = [this, &waypoints, &trajectory]() {
    arm_->setStartStateToCurrentState();
    return arm_->computeCartesianPath(waypoints, cartesian_step_, 0.0, trajectory, true);// 计算笛卡尔路径
  };
  double fraction = compute_path();// 返回计算的路径的比例
  ROS_INFO("Cartesian path to %s: %.1f%%", description.c_str(), 100.0 * fraction);
  if (fraction < required_fraction && require_octomap_)// 如果路径比例小于最小值 且使用了八叉树地图
  {
    ROS_WARN("Cartesian fraction too low; refreshing OctoMap and retrying once");
    if (refreshOctomap() && !stop_requested_.load())// 刷新八叉树 并重新规划
    {
      fraction = compute_path();
      ROS_INFO("Cartesian path retry to %s: %.1f%%", description.c_str(), 100.0 * fraction);
    }
  }
  if (!std::isfinite(fraction) || (require_complete && fraction < 1.0))
  {
    setFailure("PLANNING_FAILED", "incomplete Cartesian lift to " + description);
    return false;  // Never execute a partial lift and mistake it for reaching the lower bound.
  }
  if (fraction < required_fraction)
  {
    ROS_WARN("Cartesian fraction too low; falling back to pose planning");
    return moveToPose(target_pose, description);// 回退到关节空间路径规划
  }
  // 求解出了笛卡尔路径后，使用IterativeParabolicTimeParameterization对路径进行时间参数化
  robot_trajectory::RobotTrajectory robot_trajectory(arm_->getRobotModel(), group_name_);
  robot_trajectory.setRobotTrajectoryMsg(*arm_->getCurrentState(), trajectory);
  trajectory_processing::IterativeParabolicTimeParameterization parameterization;
  if (!parameterization.computeTimeStamps(robot_trajectory, velocity_scaling_, acceleration_scaling_))
  {
    setFailure("PLANNING_FAILED", "cannot retime Cartesian path to " + description);
    return false;
  }
  robot_trajectory.getRobotTrajectoryMsg(trajectory);
  if (trajectory.joint_trajectory.points.empty())
  {
    setFailure("PLANNING_FAILED", "empty Cartesian path to " + description);
    return false;
  }
  if (nh_.param<std::string>("/aubo_i5/aubo_hw_node/arm_backend", "") == "official")
  {
    try
    {
      std::vector<std::pair<double, double>> limits;
      for (const auto& name : trajectory.joint_trajectory.joint_names)
      {
        const auto& bounds = arm_->getRobotModel()->getVariableBounds(name);
        if (!bounds.velocity_bounded_ || !bounds.acceleration_bounded_)
          throw std::invalid_argument("missing dynamics limits for "+name);
        limits.emplace_back(bounds.max_velocity_, bounds.max_acceleration_);
      }
      const double factor = retimeCartesianSpline(trajectory.joint_trajectory, limits);
      ROS_INFO("Cartesian quintic time factor %.4f, first waypoint %.3f s", factor,
               trajectory.joint_trajectory.points.front().time_from_start.toSec());
    }
    catch (const std::exception& e)
    {
      setFailure("PLANNING_FAILED", "Cartesian timing for "+description+": "+e.what());
      return false;
    }
  }
  ROS_INFO("Retimed Cartesian path to %s: %.2f s at velocity scale %.2f",
           description.c_str(), trajectory.joint_trajectory.points.back().time_from_start.toSec(),
           velocity_scaling_);
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  plan.trajectory_ = trajectory;
  const auto start_state = arm_->getCurrentState(2.0);
  if (!start_state) { setFailure("EXECUTION_FAILED", "current state unavailable"); return false; }
  moveit::core::robotStateToRobotStateMsg(*start_state, plan.start_state_);
  moveit_msgs::MotionPlanRequest audit_request;
  audit_request.group_name = group_name_;
  if ((payload_pending_ || revalidate_trajectories_ || !planning_service_.empty()) && !revalidatePlan(plan, audit_request)) return false;
  recordPlan(plan);
  if (stop_requested_.load() || !ros::ok())
    return false;
  const bool success = runExperimentStage("execution", description, [&]() {
    if (released) rememberGoal(description, audit_request, &target_pose);
    return arm_->execute(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS;
  });
  preview_.finish(success, ros::Time::now());
  arm_->stop();
  if (!success)
    setFailure("EXECUTION_FAILED", "Cartesian path to " + description);
  return success && !stop_requested_.load();
}

bool SortingTask::liftWithRecovery(double x, double y, const std::string& description)
{
  const auto heights = liftHeightCandidates(lift_height_, lift_min_height_,
                                            lift_height_step_, lift_max_attempts_);
  std::size_t attempt = 0;
  const auto result = runHeightRecovery(heights, [&](double height) {
    ++attempt;
    ROS_INFO("Lift attempt %zu/%zu: height=%.3f m above table, target_z=%.3f m, minimum=%.3f m",
             attempt, heights.size(), height, table_z_ + height, lift_min_height_);
    // Clear the previous attempt's failure before classifying this result.
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      last_failure_.clear();
    }
    if (cartesianTo(makePose(x, y, table_z_ + height), description, true))
    {
      std_msgs::String clear;
      failure_publisher_.publish(clear);
      return HeightAttemptResult::Succeeded;
    }
    if (stop_requested_.load())
      return HeightAttemptResult::Cancelled;
    std::lock_guard<std::mutex> lock(data_mutex_);
    return last_failure_.find("PLANNING_FAILED |") == 0 ?
        HeightAttemptResult::PlanningFailed : HeightAttemptResult::ExecutionFailed;
  }, [this] { return stop_requested_.load() || !ros::ok(); });
  if (result == HeightAttemptResult::PlanningFailed)
    setFailure("PLANNING_FAILED", description + " exhausted bounded height attempts");
  return result == HeightAttemptResult::Succeeded;
}

bool SortingTask::commandInspireGripper(double position, const std::string& category)
{
  if (stop_requested_.load()) return false;
  const bool opening=std::isfinite(position) && std::abs(position-gripper_open_)<1e-6;
  const bool closing=std::isfinite(position) && std::abs(position-gripper_closed_)<1e-6;
  if (!opening && !closing) {
    setFailure("GRIPPER_FAILED","Inspire only supports full-open or force-close task commands");
    return false;
  }
  bool accepted=false;
  double last_open=std::numeric_limits<double>::quiet_NaN();
  inspire_gripper::get_openlimit limits;
  if (!inspire_open_limit_client_.call(limits) || !std::isfinite(limits.response.openmax) ||
      !std::isfinite(limits.response.openmin) || limits.response.openmin<0 ||
      limits.response.openmax>1000 || limits.response.openmax<=limits.response.openmin) {
    setFailure("GRIPPER_FAILED","Cannot read valid Inspire opening limits");
    return false;
  }
  inspire_maximum_=limits.response.openmax;
  inspire_minimum_=limits.response.openmin;
  if (stop_requested_.load()) return false;
  if (opening) {
    inspire_gripper::move_max request;
    request.request.speed=inspire_speed_;
    accepted=inspire_open_client_.call(request) && request.response.movemax_accepted;
  }
  else {
    if (inspire_maximum_-inspire_minimum_ <= inspire_min_closure_+inspire_open_tolerance_) {
      setFailure("GRIPPER_FAILED","Inspire limits leave no valid grasp opening");
      return false;
    }
    // Even a failed service call may have reached the hardware.
    inspire_load_pending_=true;
    inspire_initial_opening_=-1;
    const auto selected=inspire_force_by_class_.find(category);
    const int force=selected==inspire_force_by_class_.end() ? inspire_force_ : selected->second;
    ROS_INFO_STREAM("Inspire close class=" << category << " power=" << force << " speed=" << inspire_speed_);
    experimentEvent("gripper_command","close",category,inspire_hold_ ? "move_minhold" : "move_min",0,0,0,
        [&](std::ostream& out) {
          out << ",\"requested_power\":" << force << ",\"requested_speed\":" << inspire_speed_;
        });
    if (stop_requested_.load()) return false;
    if (inspire_hold_) {
      inspire_gripper::move_minhold request;
      request.request.speed=inspire_speed_;
      request.request.power=force;
      accepted=inspire_close_client_.call(request) && request.response.moveminhold_accepted;
    } else {
      inspire_gripper::move_min request;
      request.request.speed=inspire_speed_;
      request.request.power=force;
      accepted=inspire_close_client_.call(request) && request.response.movemin_accepted;
    }
  }
  if (!accepted) {
    if (!opening && inspire_hold_) {
      inspire_gripper::set_es stop;
      inspire_stop_client_.call(stop);
    }
    setFailure("GRIPPER_FAILED","Inspire command rejected or not acknowledged");
    return false;
  }
  const auto deadline=ros::WallTime::now()+ros::WallDuration(inspire_motion_timeout_);
  while (wallSleep(.1,stop_requested_) && ros::WallTime::now()<deadline) {
    inspire_gripper::get_grip_state status;
    if (!inspire_state_client_.call(status) || status.response.error_code!=0) break;
    const int motion=status.response.motion_state;
    if (opening && motion==1) {
      inspire_gripper::get_copen actual;
      if (!inspire_current_open_client_.call(actual) || !std::isfinite(actual.response.curopen)) break;
      last_open=actual.response.curopen;
      if (last_open<0 || last_open>inspire_maximum_+inspire_open_tolerance_) break;
      // A small overshoot is only valid for a confirmed max stop. Require
      // both status and independent opening readback near the mechanical limit.
      if (last_open>1000 && std::abs(status.response.opening-inspire_maximum_)>inspire_open_tolerance_) break;
      if (std::abs(last_open-inspire_maximum_)<=inspire_open_tolerance_) {
        inspire_load_pending_=false;
        grasp_secured_.store(false);
        ROS_INFO_STREAM("Inspire fully open: current="<<last_open<<", maximum="<<inspire_maximum_);
        return !stop_requested_.load();
      }
    }
    else if (!opening && (motion==2 || motion==6))
      return checkInspireGrip("close",motion,status.response.opening);
  }
  inspire_gripper::set_es stop;
  inspire_stop_client_.call(stop);
  std::ostringstream reason;
  reason<<"Inspire "<<(opening ? "full-open":"close")<<" failed or timed out";
  if (opening && std::isfinite(last_open)) reason<<": current="<<last_open<<", maximum="<<inspire_maximum_;
  setFailure("GRIPPER_FAILED",reason.str());
  return false;
}

bool SortingTask::checkInspireGrip(const std::string& stage, int motion, int opening)
{
  if (stop_requested_.load()) return false;
  std::string reason;
  if (motion<0) reason="夹爪状态回读失败或设备报错";
  else if (motion==2) reason="夹爪已完全闭合，疑似夹空";
  else if (motion!=6) reason="未能确认力控夹持状态";
  else if (opening>inspire_maximum_) reason="开度越界，超过全开限位，未确认夹指收拢";
  else if (opening<inspire_minimum_) reason="开度越界，低于全闭限位";
  else if (opening<=inspire_minimum_+inspire_open_tolerance_) reason="接近全闭，疑似夹空";
  else if (inspire_maximum_-opening<inspire_min_closure_) reason="接近全开，闭合行程不足";
  else if (inspire_initial_opening_>=0 && std::abs(opening-inspire_initial_opening_)>inspire_max_drift_)
    reason="夹持开度变化过大，疑似滑脱";
  if (reason.empty() && inspire_initial_opening_<0) inspire_initial_opening_=opening;
  // The 0x41 state frame remains authoritative. Use 0xD9 only to diagnose
  // suspicious force stops, never to override the failure or retry a close.
  const bool recheck=stage=="close" && motion==6 && !reason.empty();
  double readback=-1;
  if (recheck && !stop_requested_.load()) {
    inspire_gripper::get_copen actual;
    if (inspire_current_open_client_.call(actual) && std::isfinite(actual.response.curopen))
      readback=actual.response.curopen;
  }
  const double max_grip_opening=inspire_maximum_-inspire_min_closure_;
  experimentEvent("grasp_check",stage,reason,reason.empty() ? "passed" : "failed",0,0,0,
      [&](std::ostream& out) {
        out << ",\"motion_state\":" << motion << ",\"opening\":" << opening
            << ",\"initial_opening\":" << inspire_initial_opening_
            << ",\"openmin\":" << inspire_minimum_ << ",\"openmax\":" << inspire_maximum_
            << ",\"max_grip_opening\":" << max_grip_opening;
        if (recheck) {
          out << ",\"opening_readback\":";
          if (readback>=0) out << readback;
          else out << "null";
        }
      });
  std::ostringstream detail;
  detail << stage << " motion=" << motion << " opening=" << opening;
  if (recheck) {
    detail << " readback=";
    if (readback>=0) detail << readback;
    else detail << "unavailable";
    detail << " max_grip_opening=" << max_grip_opening;
  }
  if (inspire_initial_opening_>=0) detail << " initial=" << inspire_initial_opening_;
  detail << " limits=[" << inspire_minimum_ << "," << inspire_maximum_ << "]";
  if (!reason.empty()) {
    setFailure("GRASP_UNCONFIRMED",reason+" | "+detail.str());
    return false;
  }
  ROS_INFO_STREAM("Inspire grasp check " << detail.str());
  return !stop_requested_.load();
}

bool SortingTask::verifyInspireGrip(const std::string& stage)
{
  if (gripper_backend_!="inspire") return true;
  if (stop_requested_.load()) return false;
  inspire_gripper::get_grip_state status;
  if (!inspire_state_client_.call(status) || status.response.error_code!=0)
    return checkInspireGrip(stage,-1,-1);
  return checkInspireGrip(stage,status.response.motion_state,status.response.opening);
}

bool SortingTask::commandGripperImpl(double position, const std::string& category)
{
  // 通过action通信请求夹爪的控制器执行目标位置
  if (stop_requested_.load()) return false;
  if (gripper_backend_=="inspire") return commandInspireGripper(position,category);
  control_msgs::FollowJointTrajectoryGoal goal;
  goal.trajectory.joint_names = {"joint1", "joint2"};
  const auto current = arm_->getCurrentState(2.0);
  if (!current)
    return false;
  trajectory_msgs::JointTrajectoryPoint initial;
  for (const auto& joint : goal.trajectory.joint_names)
    initial.positions.push_back(current->getVariablePosition(joint));
  initial.velocities = {0.0, 0.0};
  initial.time_from_start = ros::Duration(0.0);
  goal.trajectory.points.push_back(initial);
  trajectory_msgs::JointTrajectoryPoint point;// 夹爪关节轨迹点 最后一个点
  point.positions = {position, position};
  point.velocities = {0.0, 0.0};
  point.time_from_start = ros::Duration(gripper_motion_time_);// 夹爪执行时间
  goal.trajectory.points.push_back(point);
  goal.trajectory.header.stamp = ros::Time::now() + ros::Duration(0.1);
  for (const std::string& joint_name : goal.trajectory.joint_names)
  {
    control_msgs::JointTolerance path;
    path.name = joint_name;
    path.position = 0.10;
    goal.path_tolerance.push_back(path);// 夹爪关节轨迹容差
    control_msgs::JointTolerance target;
    target.name = joint_name;
    target.position = 0.03;
    goal.goal_tolerance.push_back(target);// 夹爪关节目标容差
  }
  goal.goal_time_tolerance = ros::Duration(3.0);
  gripper_client_->sendGoal(goal);// 通过actionlib客户端发送夹爪目标轨迹
  if (!gripper_client_->waitForResult(ros::Duration(gripper_motion_time_ + 3.0)))
  {
    gripper_client_->cancelGoal();
    ROS_ERROR("Gripper command timed out");
    return false;
  }
  const actionlib::SimpleClientGoalState state = gripper_client_->getState();
  if (state != actionlib::SimpleClientGoalState::SUCCEEDED)
  {
    const auto result = gripper_client_->getResult();
    ROS_ERROR("Gripper action failed: state=%s, error_code=%d, error_string='%s'",
              state.toString().c_str(), result ? result->error_code : std::numeric_limits<int>::min(),
              result ? result->error_string.c_str() : "");
    return false;
  }
  if (std::abs(position-gripper_open_)<1e-6) grasp_secured_.store(false);
  return !stop_requested_.load();
}

}  // namespace aubo_sorting_core
