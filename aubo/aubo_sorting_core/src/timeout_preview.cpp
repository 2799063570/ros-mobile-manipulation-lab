#include <aubo_sorting_core/sorting_task.hpp>
#include "timeout_planner.hpp"
#include <moveit/kinematic_constraints/utils.h>
#include <moveit_msgs/GetPlanningScene.h>
#include <std_msgs/Time.h>

namespace aubo_sorting_core {
void SortingTask::setupTimeoutPreview() {
  timeout_replan_ = private_nh_.param("timeout_replan", false);
  if (!timeout_replan_) return;
  preview_model_ = arm_->getRobotModel();
  preview_done_ = nh_.advertise<std_msgs::Time>("/aubo_i5/aubo_hw_node/timeout_preview_done", 1);
  preview_path_ = nh_.advertise<moveit_msgs::DisplayTrajectory>("/sorting/timeout_preview", 1);
  timeout_state_sub_ = nh_.subscribe("/aubo_i5/aubo_hw_node/timeout_state", 2,
                                     &SortingTask::timeoutState, this);
}

void SortingTask::rememberGoal(const std::string& description,
    const moveit_msgs::MotionPlanRequest& request, const geometry_msgs::PoseStamped* retreat) {
  if (!timeout_replan_ || payload_pending_ || inspire_load_pending_ || grasp_secured_.load() ||
      stop_requested_.load() || feedback_fault_.load()) return;
  TimeoutGoal goal;
  goal.description = description;
  goal.request = request;
  if (retreat) {
    goal.retreat = *retreat;
    goal.request.goal_constraints = {kinematic_constraints::constructGoalConstraints(
        end_effector_link_, *retreat, 0.002, 0.01)};
  }
  preview_.begin(std::move(goal), ros::Time::now());
}

// Messages from a single subscription are serialized. The first message contains
// only the watchdog timestamp. The second contains the post-stop query result.
void SortingTask::timeoutState(const sensor_msgs::JointStateConstPtr& sample) {
  const auto stamp = sample->header.stamp;
  if (sample->name.empty() && sample->position.empty()) {
    std::lock_guard<std::mutex> lock(operation_mutex_);
    if (feedback_fault_.exchange(true)) return;
    timeout_stamp_ = stamp;
    if (stop_requested_.exchange(true)) preview_cancelled_.store(true);
    ROS_ERROR("[TimeoutPreview] 关节反馈超时，禁止继续分拣；等待停稳读数");
    return;
  }
  std_msgs::Time done;
  done.data = stamp;
  TimeoutGoal goal;
  const double age = (ros::Time::now() - stamp).toSec();
  try {
    if (timeout_stamp_.isZero() || stamp <= timeout_stamp_ || age < 0 || age > 0.2 ||
        preview_cancelled_.load() || !preview_.take(timeout_stamp_, goal)) {
      ROS_WARN("[TimeoutPreview] 无匹配的空载目标、已取消或读数过期，跳过重规划");
    } else {
      ROS_WARN_STREAM("[TimeoutPreview] 从停稳位置重新规划一次（仅预览） " << goal.description);
      previewFromStop(*sample, std::move(goal));
    }
  } catch (const std::exception& e) {
    ROS_ERROR_STREAM("[TimeoutPreview] 重规划失败，保持锁停 " << e.what());
  }
  timeout_stamp_ = ros::Time();
  preview_done_.publish(done);
}

void SortingTask::previewFromStop(const sensor_msgs::JointState& sample, TimeoutGoal goal) {
  moveit_msgs::GetPlanningScene get;
  get.request.components.components = 1023;
  if (!nh_.serviceClient<moveit_msgs::GetPlanningScene>("/get_planning_scene").call(get))
    throw std::runtime_error("cannot fetch planning scene");
  moveit_msgs::DisplayTrajectory display;
  const auto samples = planStoppedPath(preview_model_, get.response.scene, sample, goal, group_name_,
      end_effector_link_, cartesian_step_, trajectory_audit_step_,
      [this](moveit_msgs::GetCartesianPath& srv) {
        return ros::ok() && !preview_cancelled_.load() &&
            nh_.serviceClient<moveit_msgs::GetCartesianPath>("/compute_cartesian_path").call(srv);
      },
      [this](moveit_msgs::GetMotionPlan& srv) {
        return ros::ok() && !preview_cancelled_.load() &&
            nh_.serviceClient<moveit_msgs::GetMotionPlan>("/plan_kinematic_path").call(srv);
      }, display);
  if (preview_cancelled_.load() || !ros::ok()) return;
  if (!samples) {
    ROS_WARN_STREAM("[TimeoutPreview] 停稳位置已满足目标，无需移动，保持锁停 " << goal.description);
    return;
  }
  preview_path_.publish(display);
  ROS_WARN_STREAM("[TimeoutPreview] 路径通过检查 " << goal.description << "，采样 " << samples
                  << "，仅预览，未执行；检查现场后需人工重启");
}
}  // namespace aubo_sorting_core
