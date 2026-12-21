// Adapted from AUBO aubo_controller 1.3.3. See LICENSE.
#pragma once
#include <actionlib/server/action_server.h>
#include <control_msgs/FollowJointTrajectoryAction.h>
#include <std_msgs/String.h>
#include <array>
#include <functional>

namespace aubo_official
{
constexpr size_t axes = 6;
using Values = std::array<double, axes>;
using Point = trajectory_msgs::JointTrajectoryPoint;
using Path = trajectory_msgs::JointTrajectory;
using Result = control_msgs::FollowJointTrajectoryResult;
using Server = actionlib::ActionServer<control_msgs::FollowJointTrajectoryAction>;
using Handle = Server::GoalHandle;

struct Limits
{
    Values lower, upper, velocity, acceleration;
    Values path, goal;
    double stopped_velocity, goal_time;
};

// All callbacks and update() run on the producer thread. No second ROS writer
// or unacknowledged command topic between action cancellation and the SDK.
class JointTrajectoryAction
{
public:
    JointTrajectoryAction(ros::NodeHandle& nh, const std::vector<std::string>& names,
                          const Limits& limits, const Values& hold, std::function<void()> stop);
    void update(const ros::Time& now, const Values& position, const Values& velocity);
    const Values& command() const { return command_; }
    void fault(const std::string& reason);

private:
    void goalCB(Handle goal);
    void cancelCB(Handle goal);
    void abortGoal(int code, const std::string& reason, bool cancel = false);
    void trajectoryExecutionCallback(const std_msgs::String::ConstPtr& msg);
    Server action_server_;
    ros::Subscriber stop_sub_;
    Handle active_goal_;
    const Limits limits_;
    Values command_, last_velocity_{}, actual_, velocity_{};
    std::function<void()> stop_;
    bool ready_ = false, active_ = false, stopped_ = false;
    Path current_traj_;
    size_t segment_ = 1;
    ros::Duration elapsed_;
    ros::Time start_;
    control_msgs::FollowJointTrajectoryFeedback feedback_;
};
}  // namespace aubo_official
