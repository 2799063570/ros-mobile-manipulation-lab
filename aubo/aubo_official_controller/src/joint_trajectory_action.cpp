// Port of aubo_controller/src/joint_trajectory_action.cpp and the 200 Hz
// MotionControllerSimulator._motion_worker in aubo_robot_simulator. See LICENSE.
#include "joint_trajectory_action.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

namespace aubo_official
{
namespace
{
Result result(int code, const std::string& text)
{
    Result r;
    r.error_code = code;
    r.error_string = text;
    return r;
}

// Preserve the vendor quintic boundary conditions. Use one integer ROS
// duration for the entire path so segment boundaries never add extra ticks.
void interpolate(const Point& a, const Point& b, ros::Duration elapsed, Point& out)
{
    const double T = (b.time_from_start - a.time_from_start).toSec();
    const double t = (elapsed - a.time_from_start).toSec();
    const double T2 = T*T, T3 = T2*T, T4 = T3*T, T5 = T4*T;
    out.time_from_start = elapsed;
    for (size_t i = 0; i < axes; ++i)
    {
        const double h = b.positions[i] - a.positions[i];
        const double v = a.velocities[i], w = b.velocities[i];
        const double x = a.accelerations[i], y = b.accelerations[i];
        const double a2 = 0.5*x;
        const double a3 = 0.5/T3*(20*h - (8*w+12*v)*T - (3*x-y)*T2);
        const double a4 = 0.5/T4*(-30*h + (14*w+16*v)*T + (3*x-2*y)*T2);
        const double a5 = 0.5/T5*(12*h - 6*(w+v)*T + (y-x)*T2);
        out.positions[i] = a.positions[i] + t*(v+t*(a2+t*(a3+t*(a4+t*a5))));
        out.velocities[i] = v+t*(2*a2+t*(3*a3+t*(4*a4+t*5*a5)));
        out.accelerations[i] = 2*a2+t*(6*a3+t*(12*a4+t*20*a5));
    }
}

bool valid(const std::vector<double>& values)
{
    return values.size() == axes && std::all_of(values.begin(), values.end(),
                                                [](double x){return std::isfinite(x);});
}

std::string violation(const std::string& name, ros::Duration time, const char* field,
                      double value, double limit)
{
    std::ostringstream out;
    out << name << " at t=" << time.toSec() << " s: " << field << "=" << value
        << ", limit=" << limit;
    return out.str();
}

// Validate the same samples the cabinet will consume, including the
// transition to a stationary hold. Bound time spent on the producer thread.
std::string sampleError(const Path& path, const Limits& limits, const Values& hold)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);
    const auto& points = path.points;
    const auto end = points.back().time_from_start;
    Point p = points.front();
    Values previous = hold, velocity{};
    size_t segment = 1;
    bool final_hold = false;
    for (ros::Duration t; ; t += ros::Duration(0, 5000000))
    {
        if (std::chrono::steady_clock::now() > deadline)
            return "Sample validation exceeded 20 ms at trajectory t=" + std::to_string(t.toSec()) + " s";
        while (segment+1 < points.size() && t > points[segment].time_from_start) ++segment;
        if (t < end) interpolate(points[segment-1], points[segment], t, p);
        else p = points.back();
        for (size_t i=0; i<axes; ++i)
        {
            const double q = p.positions[i], v = (q-previous[i])/0.005;
            const double a = (v-velocity[i])/0.005;
            const auto& name = path.joint_names[i];
            if (!std::isfinite(q)) return "Nonfinite interpolated position for " + name;
            if (q < limits.lower[i] || q > limits.upper[i])
                return violation(name, t, "position_rad", q, q < limits.lower[i] ? limits.lower[i] : limits.upper[i]);
            if (std::abs(v) > limits.velocity[i]+1e-6)
                return violation(name, t, "velocity_rad_s", v, limits.velocity[i]);
            if (std::abs(a) > limits.acceleration[i]+1e-6)
                return violation(name, t, "acceleration_rad_s2", a, limits.acceleration[i]);
            previous[i] = q;
            velocity[i] = v;
        }
        if (final_hold) return {};
        final_hold = t >= end;
    }
}
}  // namespace

JointTrajectoryAction::JointTrajectoryAction(ros::NodeHandle& nh, const std::vector<std::string>& names,
    const Limits& limits, const Values& hold, std::function<void()> stop)
    : action_server_(nh, "aubo_i5_controller/follow_joint_trajectory",
                     [this](Handle g){ goalCB(g); }, [this](Handle g){ cancelCB(g); }, false),
      limits_(limits), command_(hold), actual_(hold), stop_(std::move(stop))
{
    feedback_.joint_names = names;
    for (auto* p : {&feedback_.actual, &feedback_.desired, &feedback_.error})
    {
        p->positions.resize(axes);
        p->velocities.resize(axes);
    }
    feedback_.desired.accelerations.resize(axes);
    stop_sub_ = nh.subscribe("/trajectory_execution_event", 1,
                              &JointTrajectoryAction::trajectoryExecutionCallback, this);
    action_server_.start();
}

void JointTrajectoryAction::goalCB(Handle goal)
{
    const auto reject = [&](const std::string& reason, int code = Result::INVALID_GOAL) {
        ROS_WARN_STREAM("[AuboOfficial] " << reason);
        goal.setRejected(result(code, reason), reason);
    };
    const auto& request = *goal.getGoal();
    const auto& path = request.trajectory;
    if (!ready_ || stopped_ || active_) return reject("Controller unavailable or busy");
    if (path.points.size() < 2 || path.points.front().time_from_start < ros::Duration())
        return reject("Expected a timed MoveIt path");
    if (!request.path_tolerance.empty() || !request.goal_tolerance.empty() ||
        !request.goal_time_tolerance.isZero())
        return reject("Only configured controller tolerances are supported");
    if (path.joint_names.size() != axes) return reject("Expected six joints", Result::INVALID_JOINTS);
    std::array<size_t, axes> order;
    for (size_t i = 0; i < axes; ++i)
    {
        const auto it = std::find(path.joint_names.begin(), path.joint_names.end(), feedback_.joint_names[i]);
        if (it == path.joint_names.end()) return reject("Joint names do not match", Result::INVALID_JOINTS);
        order[i] = it - path.joint_names.begin();
    }
    Path mapped;
    mapped.joint_names = feedback_.joint_names;
    mapped.points.reserve(path.points.size());
    for (const auto& p : path.points)
    {
        if (!valid(p.positions) || !valid(p.velocities) || !valid(p.accelerations) ||
            (!mapped.points.empty() && p.time_from_start <= mapped.points.back().time_from_start))
            return reject("Invalid positions, derivatives or timestamp");
        Point point;
        point.time_from_start = p.time_from_start;
        for (size_t i = 0; i < axes; ++i)
        {
            const auto j = order[i];
            const auto& name = mapped.joint_names[i];
            if (p.positions[j] < limits_.lower[i] || p.positions[j] > limits_.upper[i])
                return reject(violation(name, p.time_from_start, "position_rad", p.positions[j],
                              p.positions[j] < limits_.lower[i] ? limits_.lower[i] : limits_.upper[i]));
            if (std::abs(p.velocities[j]) > limits_.velocity[i] + 1e-6)
                return reject(violation(name, p.time_from_start, "velocity_rad_s", p.velocities[j], limits_.velocity[i]));
            if (std::abs(p.accelerations[j]) > limits_.acceleration[i] + 1e-6)
                return reject(violation(name, p.time_from_start, "acceleration_rad_s2", p.accelerations[j], limits_.acceleration[i]));
            point.positions.push_back(p.positions[j]);
            point.velocities.push_back(p.velocities[j]);
            point.accelerations.push_back(p.accelerations[j]);
        }
        mapped.points.push_back(std::move(point));
    }
    auto& first = mapped.points.front();
    for (size_t i = 0; i < axes; ++i)
    {
        if (std::abs(first.positions[i]-actual_[i]) > 0.01 ||
            std::abs(first.positions[i]-command_[i]) > 0.01 ||
            std::abs(velocity_[i]) > limits_.stopped_velocity ||
            std::abs(first.velocities[i]) > 1e-5 ||
            std::abs(mapped.points.back().velocities[i]) > 1e-5)
            return reject("Expected a stationary start at current position and a stationary end");
        if (first.time_from_start.isZero()) first.positions[i] = command_[i];
    }
    if (!first.time_from_start.isZero())
    {
        Point hold;
        hold.positions.assign(command_.begin(), command_.end());
        hold.velocities.resize(axes);
        hold.accelerations.resize(axes);
        mapped.points.insert(mapped.points.begin(), hold);
    }
    const auto error = sampleError(mapped, limits_, command_);
    if (!error.empty()) return reject(error);
    const auto now = ros::Time::now();
    if (!path.header.stamp.isZero() && path.header.stamp < now - ros::Duration(0.1))
        return reject("Expired trajectory", Result::OLD_HEADER_TIMESTAMP);
    start_ = std::max(now, path.header.stamp);
    elapsed_ = ros::Duration();
    segment_ = 1;
    current_traj_ = std::move(mapped);
    goal.setAccepted();
    active_goal_ = goal;
    active_ = true;
}

void JointTrajectoryAction::cancelCB(Handle goal)
{
    if (active_ && active_goal_ == goal) abortGoal(Result::INVALID_GOAL, "Canceled", true);
}

void JointTrajectoryAction::trajectoryExecutionCallback(const std_msgs::String::ConstPtr& msg)
{
    if (active_ && msg->data == "stop") abortGoal(Result::INVALID_GOAL, "MoveIt stop", true);
}

void JointTrajectoryAction::fault(const std::string& reason)
{
    abortGoal(Result::PATH_TOLERANCE_VIOLATED, reason);
}

void JointTrajectoryAction::abortGoal(int code, const std::string& reason, bool cancel)
{
    if (stopped_) return;
    stopped_ = true;
    stop_();
    ROS_ERROR_STREAM("[AuboOfficial] " << reason << " (restart required)");
    if (!active_) return;
    if (cancel) active_goal_.setCanceled(result(code, reason), reason);
    else active_goal_.setAborted(result(code, reason), reason);
    active_ = false;
}

void JointTrajectoryAction::update(const ros::Time& now, const Values& position, const Values& velocity)
{
    if (stopped_) return;
    actual_ = position;
    velocity_ = velocity;
    ready_ = true;
    if (!active_ || now < start_) return;
    const auto& points = current_traj_.points;
    const auto end = points.back().time_from_start;
    while (segment_+1 < points.size() && elapsed_ > points[segment_].time_from_start) ++segment_;
    auto& desired = feedback_.desired;
    if (elapsed_ < end) interpolate(points[segment_-1], points[segment_], elapsed_, desired);
    else desired = points.back();

    bool reached = elapsed_ >= end;
    Values next, speed;
    for (size_t i = 0; i < axes; ++i)
    {
        next[i] = desired.positions[i];
        speed[i] = (next[i]-command_[i])/0.005;
        const double error = next[i]-position[i];
        if (!std::isfinite(error) || !std::isfinite(velocity[i]) ||
            next[i] < limits_.lower[i] || next[i] > limits_.upper[i] ||
            std::abs(speed[i]) > limits_.velocity[i]+1e-6 ||
            std::abs((speed[i]-last_velocity_[i])/0.005) > limits_.acceleration[i]+1e-6 ||
            std::abs(error) > limits_.path[i])
            return fault("Position, motion or tracking limit: " + feedback_.joint_names[i]);
        reached &= std::abs(error) <= limits_.goal[i] && std::abs(velocity[i]) <= limits_.stopped_velocity;
        feedback_.actual.positions[i] = position[i];
        feedback_.actual.velocities[i] = velocity[i];
        feedback_.error.positions[i] = error;
        feedback_.error.velocities[i] = desired.velocities[i]-velocity[i];
    }
    command_ = next;
    last_velocity_ = speed;
    feedback_.header.stamp = now;
    feedback_.actual.time_from_start = elapsed_;
    active_goal_.publishFeedback(feedback_);
    if (reached)
    {
        active_goal_.setSucceeded();
        active_ = false;
        last_velocity_.fill(0);
    }
    else if ((elapsed_-end).toSec() > limits_.goal_time)
        abortGoal(Result::GOAL_TOLERANCE_VIOLATED, "Final position or velocity outside tolerance");
    else elapsed_ += ros::Duration(0, 5000000);
}
}  // namespace aubo_official
