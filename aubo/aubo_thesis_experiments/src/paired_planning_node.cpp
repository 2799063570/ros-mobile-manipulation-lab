#include <aubo_moveit_config/spline_dynamics.h>
#include <aubo_sorting_core/trajectory_audit.hpp>
#include <aubo_thesis_experiments/PlanOnScene.h>
#include <aubo_thesis_experiments/RetimeOnScene.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <pluginlib/class_loader.hpp>
#include <ros/ros.h>

#include <stdexcept>

#include "wait_for_moveit.hpp"

namespace {
using planning_request_adapter::PlanningRequestAdapter;
using planning_request_adapter::PlanningRequestAdapterPtr;
using aubo_moveit_config::spline_dynamics::Polynomial;

// Sample the controller quintic, including the planned transition from rest.
moveit_msgs::RobotTrajectory sampleSpline(const moveit_msgs::RobotTrajectory& trajectory,
                                           const moveit_msgs::RobotState& start)
{
  const auto& joints = trajectory.joint_trajectory;
  moveit_msgs::RobotTrajectory sampled;
  sampled.joint_trajectory.joint_names = joints.joint_names;
  trajectory_msgs::JointTrajectoryPoint previous;
  for (const auto& name : joints.joint_names)
  {
    const auto it = std::find(start.joint_state.name.begin(), start.joint_state.name.end(), name);
    if (it == start.joint_state.name.end())
      throw std::runtime_error("start is missing a spline joint");
    previous.positions.push_back(start.joint_state.position.at(it - start.joint_state.name.begin()));
  }
  previous.velocities.resize(joints.joint_names.size(), 0.0);
  previous.accelerations = previous.velocities;
  for (const auto& point : joints.points)
  {
    const double duration = (point.time_from_start - previous.time_from_start).toSec();
    if (duration == 0.0 && sampled.joint_trajectory.points.empty() &&
        point.positions == previous.positions)
    {
      sampled.joint_trajectory.points.push_back(point);
      previous = point;
      continue;
    }
    const double count = std::ceil(duration / 0.01);
    if (!std::isfinite(count) || count <= 0 || count > 100000 ||
        sampled.joint_trajectory.points.size() + count > 100000)
      throw std::runtime_error("invalid spline duration or too many samples");
    const auto steps = static_cast<unsigned int>(count);
    std::vector<Polynomial> polynomials;
    for (std::size_t j = 0; j < joints.joint_names.size(); ++j)
      polynomials.push_back(aubo_moveit_config::spline_dynamics::quintic(
          previous.positions.at(j), previous.velocities.at(j), previous.accelerations.at(j),
          point.positions.at(j), point.velocities.at(j), point.accelerations.at(j), duration));
    for (unsigned int i = 1; i <= steps; ++i)
    {
      trajectory_msgs::JointTrajectoryPoint sample;
      for (const auto& polynomial : polynomials)
        sample.positions.push_back(aubo_moveit_config::spline_dynamics::evaluate(
            polynomial, static_cast<double>(i) / steps));
      sampled.joint_trajectory.points.push_back(sample);
    }
    previous = point;
  }
  return sampled;
}

class PairedPlanning
{
public:
  PairedPlanning()
    : private_("~"), loader_("robot_description"),
      plugins_("moveit_core", "planning_request_adapter::PlanningRequestAdapter")
  {
    const auto model = loader_.getModel();
    if (!model)
      throw std::runtime_error("robot_description unavailable");
    // Initialize MoveIt's thread-local robot collision geometry before ros::spin()
    // serves a trial. Each request still reconstructs its supplied full scene.
    const planning_scene::PlanningScene warm_collision_cache(model);
    pipeline_.reset(new planning_pipeline::PlanningPipeline(
        model, private_, "ompl_interface/OMPLPlanner", std::vector<std::string>{}));
    if (!pipeline_->getPlannerManager())
      throw std::runtime_error("OMPL planning plugin unavailable");
    pipeline_->displayComputedMotionPlans(false);
    const std::vector<std::string> adapter_names{
        "aubo_moveit_config/LimitSplineDynamics",
        "default_planner_request_adapters/AddRuckigTrajectorySmoothing",
        "aubo_moveit_config/ZeroBoundaryAcceleration",
        "default_planner_request_adapters/AddTimeParameterization"};
    for (const auto& name : adapter_names)
    {
      PlanningRequestAdapterPtr adapter = plugins_.createUniqueInstance(name);
      adapter->initialize(private_);
      adapters_.push_back(std::move(adapter));
    }
    private_.setParam("timing_adapters", adapter_names);
    plan_service_ = nh_.advertiseService("/thesis_experiment/rrt_on_scene", &PairedPlanning::plan, this);
    retime_service_ = nh_.advertiseService("/thesis_experiment/retime_on_scene", &PairedPlanning::retime, this);
    if (private_.param("native_nsg", false))
    {
      nsg_pipeline_.reset(new planning_pipeline::PlanningPipeline(
          model, private_, "nsg_rrt_minimal/NSGPlanner", std::vector<std::string>{}));
      if (!nsg_pipeline_->getPlannerManager())
        throw std::runtime_error("native NSG planning plugin unavailable");
      nsg_pipeline_->displayComputedMotionPlans(false);
      nsg_service_ = nh_.advertiseService("/thesis_experiment/nsg_native_on_scene", &PairedPlanning::planNsg, this);
    }
  }

private:
  planning_scene::PlanningScenePtr sceneFrom(const moveit_msgs::PlanningScene& msg)
  {
    planning_scene::PlanningScenePtr scene(new planning_scene::PlanningScene(loader_.getModel()));
    if (msg.is_diff || !scene->setPlanningSceneMsg(msg))
      throw std::runtime_error("a complete PlanningScene is required");
    return scene;
  }

  bool plan(aubo_thesis_experiments::PlanOnScene::Request& request,
            aubo_thesis_experiments::PlanOnScene::Response& response)
  {
    auto& output = response.motion_plan_response;
    output.error_code.val = moveit_msgs::MoveItErrorCodes::PLANNING_FAILED;
    try
    {
      const auto& motion = request.motion_plan_request;
      const auto& configs = pipeline_->getPlannerManager()->getPlannerConfigurations();
      const auto config = configs.find(motion.group_name + "[RRTConnect]");
      if (motion.planner_id != "RRTConnect" || config == configs.end() ||
          config->second.config.at("type") != "geometric::RRTConnect")
        throw std::runtime_error("explicit RRT-Connect configuration is required");
      generate(*pipeline_, request, output);
    }
    catch (const std::exception& error)
    {
      ROS_ERROR_STREAM("Frozen RRT-Connect: " << error.what());
    }
    return true;
  }

  bool planNsg(aubo_thesis_experiments::PlanOnScene::Request& request,
               aubo_thesis_experiments::PlanOnScene::Response& response)
  {
    auto& output = response.motion_plan_response;
    output.error_code.val = moveit_msgs::MoveItErrorCodes::PLANNING_FAILED;
    try
    {
      if (request.motion_plan_request.planner_id != "NSG-RRT-Connect")
        throw std::runtime_error("explicit NSG-RRT-Connect configuration is required");
      generate(*nsg_pipeline_, request, output);
    }
    catch (const std::exception& error)
    {
      ROS_ERROR_STREAM("Frozen NSG-RRT-Connect: " << error.what());
    }
    return true;
  }

  void generate(const planning_pipeline::PlanningPipeline& pipeline,
                const aubo_thesis_experiments::PlanOnScene::Request& request,
                moveit_msgs::MotionPlanResponse& output)
  {
    planning_interface::MotionPlanResponse result;
    const auto begin = ros::WallTime::now();
    const auto scene = sceneFrom(request.scene);
    const auto scene_ready = ros::WallTime::now();
    const bool solved = pipeline.generatePlan(scene, request.motion_plan_request, result);
    result.getMessage(output);
    ROS_DEBUG_NAMED("paired_timing", "%s scene rebuild %.3f s, planning pipeline %.3f s",
                    request.motion_plan_request.planner_id.c_str(), (scene_ready-begin).toSec(),
                    (ros::WallTime::now()-scene_ready).toSec());
    if (!solved && output.error_code.val == moveit_msgs::MoveItErrorCodes::SUCCESS)
      output.error_code.val = moveit_msgs::MoveItErrorCodes::PLANNING_FAILED;
  }

  bool retime(aubo_thesis_experiments::RetimeOnScene::Request& request,
              aubo_thesis_experiments::RetimeOnScene::Response& response)
  {
    try
    {
      const auto scene = sceneFrom(request.scene);
      const auto& motion = request.motion_plan_request;
      const auto& start = motion.start_state;
      const auto audit = [&](const moveit_msgs::RobotTrajectory& trajectory) {
        return aubo_sorting_core::auditTrajectory(*scene, start, trajectory, motion.group_name,
                                                0.02, motion.path_constraints, motion.goal_constraints);
      };
      const auto raw = audit(request.trajectory);
      if (!raw.valid)
        throw std::runtime_error(raw.reason);
      if (request.check_only)
      {
        const auto sampled = audit(sampleSpline(request.trajectory, start));
        response.samples_checked = sampled.samples;
        response.success = sampled.valid;
        response.reason = sampled.reason;
        return true;
      }
      auto path = request.trajectory;
      auto& points = path.joint_trajectory.points;
      points.erase(std::unique(points.begin(), points.end(), [](const trajectory_msgs::JointTrajectoryPoint& first,
                                                               const trajectory_msgs::JointTrajectoryPoint& second) {
        return first.positions == second.positions;
      }), points.end());
      if (points.size() < 2)
        throw std::runtime_error("at least two distinct waypoints are required");
      for (auto& point : points)
      {
        point.velocities.clear();
        point.accelerations.clear();
        point.effort.clear();
        point.time_from_start = ros::Duration(0.0);
      }
      path.joint_trajectory.header.stamp = ros::Time(0);
      const PlanningRequestAdapter::PlannerFn raw_path =
          [&](const planning_scene::PlanningSceneConstPtr&, const planning_interface::MotionPlanRequest& req,
              planning_interface::MotionPlanResponse& result) {
            moveit::core::RobotState state(scene->getCurrentState());
            if (!moveit::core::robotStateMsgToRobotState(start, state, false))
              return false;
            result.trajectory_.reset(new robot_trajectory::RobotTrajectory(loader_.getModel(), req.group_name));
            result.trajectory_->setRobotTrajectoryMsg(state, path);
            result.error_code_.val = moveit_msgs::MoveItErrorCodes::SUCCESS;
            return true;
          };
      PlanningRequestAdapter::PlannerFn timing = raw_path;
      for (auto it = adapters_.rbegin(); it != adapters_.rend(); ++it)
      {
        const auto adapter = *it;
        const auto inner = timing;
        timing = [adapter, inner](const planning_scene::PlanningSceneConstPtr& frozen,
                                 const planning_interface::MotionPlanRequest& req,
                                 planning_interface::MotionPlanResponse& result) {
          std::vector<std::size_t> added;
          return adapter->adaptAndPlan(inner, frozen, req, result, added);
        };
      }
      planning_interface::MotionPlanResponse timed;
      if (!timing(scene, motion, timed) || !timed.trajectory_)
        throw std::runtime_error("common MoveIt timing adapters refused the path");
      timed.trajectory_->getRobotTrajectoryMsg(response.trajectory);
      const auto sampled = audit(sampleSpline(response.trajectory, start));
      response.samples_checked = sampled.samples;
      response.success = sampled.valid;
      response.reason = sampled.reason;
    }
    catch (const std::exception& error)
    {
      response.reason = error.what();
    }
    return true;
  }

  ros::NodeHandle nh_, private_;
  robot_model_loader::RobotModelLoader loader_;
  pluginlib::ClassLoader<PlanningRequestAdapter> plugins_;
  std::vector<PlanningRequestAdapterPtr> adapters_;
  std::unique_ptr<planning_pipeline::PlanningPipeline> pipeline_, nsg_pipeline_;
  ros::ServiceServer plan_service_, retime_service_, nsg_service_;
};
}  // namespace

int main(int argc, char** argv)
{
  ros::init(argc, argv, "paired_planning");
  if (!aubo_thesis_experiments::waitForMoveIt())
    return 0;
  try
  {
    PairedPlanning node;
    ros::spin();
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
}
