// Single-writer real-cell adapter for the AUBO controller port.
#include "joint_trajectory_action.h"
#include <aubo_ros_control/aubo_hardware_interface.h>
#include <aubo_ros_control/fixed_step_clock.h>
#include <ros/callback_queue.h>
#include <ros/package.h>
#include <sensor_msgs/JointState.h>
#include <urdf/model.h>
#include <clocale>
#include <unistd.h>

namespace
{
using namespace aubo_official;
using Hardware = aubo_ros_control::AuboHardwareInterface;
using Clock = aubo_ros_control::FixedStepClock;

double positive(const std::string& key)
{
    double v;
    if (!ros::param::get(key, v) || !std::isfinite(v) || v <= 0.0)
        throw std::runtime_error("Missing or invalid limit " + key);
    return v;
}

Limits loadLimits(const std::vector<std::string>& names)
{
    urdf::Model model;
    if (!model.initParam("/robot_description")) throw std::runtime_error("Missing URDF");
    const std::string constraints = "aubo_i5_controller/constraints/";
    Limits limits;
    limits.stopped_velocity = positive(constraints+"stopped_velocity_tolerance");
    limits.goal_time = positive(constraints+"goal_time");
    for (size_t i = 0; i < axes; ++i)
    {
        auto joint = model.getJoint(names[i]);
        if (!joint || !joint->limits || !(joint->limits->lower < joint->limits->upper))
            throw std::runtime_error("Missing position bounds for " + names[i]);
        limits.lower[i] = joint->limits->lower;
        limits.upper[i] = joint->limits->upper;
        const auto prefix = "/robot_description_planning/joint_limits/"+names[i]+"/";
        limits.velocity[i] = std::min(positive(prefix+"max_velocity"), joint->limits->velocity);
        limits.acceleration[i] = positive(prefix+"max_acceleration");
        limits.path[i] = positive(constraints+names[i]+"/trajectory");
        // AUBO JointTrajectoryAction::DEFAULT_GOAL_THRESHOLD_.
        limits.goal[i] = std::min(0.002, positive(constraints+names[i]+"/goal"));
    }
    return limits;
}

int run(ros::NodeHandle nh, ros::NodeHandle priv)
{
    const std::vector<std::string> names{"shoulder_joint", "upperArm_joint", "foreArm_joint",
                                         "wrist1_joint", "wrist2_joint", "wrist3_joint"};
    std::vector<std::string> configured;
    if (!priv.getParam("joint_names", configured) || configured != names ||
        priv.param("hybrid_control_enabled", false) || !priv.param("enable_motion_control", false) ||
        !priv.param("require_real_robot", false) || ros::Time::isSimTime())
        throw std::runtime_error("Official port requires the real six-axis i5, MoveIt and wall time");
    const auto limits = loadLimits(names);
    const int max_ticks = priv.param("mac_buffer_target", 300) / axes;
    const auto sdk = ros::package::getPath("aubo_sdk");
    if (sdk.empty() || ::chdir(sdk.c_str()) != 0) throw std::runtime_error("Missing aubo_sdk");
    Hardware hw(priv);
    if (!hw.init()) return 1;
    ros::AsyncSpinner diagnostics(2);
    diagnostics.start();
    auto* commands = hw.get<hardware_interface::PositionJointInterface>();
    std::vector<hardware_interface::JointHandle> handles;
    Values hold, position, velocity;
    const ros::Duration period(0, 5000000);
    hw.read(ros::Time::now(), period);
    for (size_t i = 0; i < axes; ++i)
    {
        handles.push_back(commands->getHandle(names[i]));
        hold[i] = handles.back().getPosition();
        if (!std::isfinite(hold[i]) || hold[i] < limits.lower[i] || hold[i] > limits.upper[i])
            throw std::runtime_error("Invalid initial position: "+names[i]);
    }
    hardware_interface::ControllerInfo controller;
    controller.name = "aubo_i5_controller";
    controller.claimed_resources.emplace_back("hardware_interface::PositionJointInterface",
                                              std::set<std::string>(names.begin(), names.end()));
    if (!hw.prepareSwitch({controller}, {})) throw std::runtime_error("Cannot claim joint commands");
    hw.doSwitch({controller}, {});

    // Keep the SDK timer on the default queue. Goal/cancel callbacks have a
    // single owner, including while backpressure pauses trajectory time.
    ros::CallbackQueue callbacks;
    nh.setCallbackQueue(&callbacks);
    auto publisher = nh.advertise<sensor_msgs::JointState>("joint_states", 1);
    sensor_msgs::JointState state;
    state.name = names;
    JointTrajectoryAction action(nh, names, limits, hold, [&hw]{ hw.requestExecutionStop(); });
    ROS_INFO("[AuboOfficial] AUBO action + quintic interpolation, 200 Hz, shared SDK transport");
    auto last = Clock::Clock::now();
    Clock clock(last);
    auto publish_at = last;
    while (ros::ok() && hw.isConnected())
    {
        std::this_thread::sleep_until(clock.deadline());
        const auto woke = Clock::Clock::now();
        const auto due = clock.pending(woke);
        if (due > static_cast<size_t>(max_ticks))
        {
            action.fault("Control loop stalled");
            break;
        }
        const ros::Duration wall_period(std::chrono::duration<double>(woke-last).count());
        last = woke;
        callbacks.callAvailable(ros::WallDuration(0));
        for (size_t tick = 0; tick < due && ros::ok() && hw.isConnected(); ++tick)
        {
            const auto now = ros::Time::now();
            hw.read(now, period);
            for (size_t i = 0; i < axes; ++i)
            {
                position[i] = handles[i].getPosition();
                velocity[i] = handles[i].getVelocity();
            }
            if (woke >= publish_at)
            {
                state.header.stamp = now;
                state.position.assign(position.begin(), position.end());
                state.velocity.assign(velocity.begin(), velocity.end());
                publisher.publish(state);
                publish_at = woke + std::chrono::milliseconds(20);
            }
            if (!hw.canGenerateJtcSample())
            {
                clock.defer(Clock::Clock::now());
                break;
            }
            action.update(now, position, velocity);
            if (!hw.isConnected()) break;
            for (size_t i = 0; i < axes; ++i) handles[i].setCommand(action.command()[i]);
            hw.write(now, tick == 0 ? wall_period : period);
            clock.advance();
        }
    }
    const bool failed = !hw.isConnected();
    if (failed) action.fault("Hardware stopped");
    hw.shutdown();
    return failed ? 1 : 0;
}
}  // namespace

int main(int argc, char** argv)
{
    // log4cxx converts the SDK adapter's UTF-8 messages at initialization.
    // Keep numeric parsing independent of the operator's locale.
    if (!std::setlocale(LC_CTYPE, "C.UTF-8")) std::setlocale(LC_CTYPE, "");
    ros::init(argc, argv, "aubo_hw_node");
    try { return run(ros::NodeHandle(), ros::NodeHandle("~")); }
    catch (const std::exception& e) { ROS_FATAL("[AuboOfficial] %s", e.what()); return 1; }
}
