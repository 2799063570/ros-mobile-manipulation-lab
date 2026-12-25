#pragma once

#include <geometry_msgs/PoseStamped.h>
#include <moveit_msgs/MotionPlanRequest.h>
#include <mutex>
#include <utility>

namespace aubo_sorting_core {
struct TimeoutGoal {
  std::string description;
  moveit_msgs::MotionPlanRequest request;
  geometry_msgs::PoseStamped retreat;
};

// The action result may arrive before the driver's stop acknowledgement.
// Match the original watchdog timestamp, never the later snapshot arrival.
class TimeoutPreview {
 public:
  void begin(TimeoutGoal goal, ros::Time now) {
    std::lock_guard<std::mutex> lock(mutex_);
    goal_ = std::move(goal);
    begin_ = now;
    end_ = ros::Time();
  }
  void finish(bool success, ros::Time now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (success) begin_ = ros::Time();
    else if (end_.isZero()) end_ = now;
  }
  void clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    begin_ = ros::Time();
  }
  bool take(ros::Time fault, TimeoutGoal& goal) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (begin_.isZero() || fault < begin_ || (!end_.isZero() && fault > end_)) return false;
    begin_ = ros::Time();
    goal = std::move(goal_);
    return true;
  }
 private:
  std::mutex mutex_;
  ros::Time begin_, end_;
  TimeoutGoal goal_;
};
}  // namespace aubo_sorting_core
