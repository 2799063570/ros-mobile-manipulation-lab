#include <aubo_sorting_core/timeout_preview.hpp>
#include <gtest/gtest.h>
#include "../src/timeout_planner.hpp"
#include <urdf_parser/urdf_parser.h>
#include <moveit/kinematic_constraints/utils.h>

using namespace aubo_sorting_core;

TEST(TimeoutPreview, MatchesWatchdogBeforeActionFailureOnlyOnce) {
  TimeoutPreview preview;
  TimeoutGoal original, captured;
  original.description = "can retreat";
  original.retreat.pose.position.z = 0.35;
  preview.begin(original, ros::Time(10));
  preview.finish(false, ros::Time(12));
  EXPECT_FALSE(preview.take(ros::Time(9), captured));
  EXPECT_FALSE(preview.take(ros::Time(13), captured));
  ASSERT_TRUE(preview.take(ros::Time(11), captured));
  EXPECT_EQ(captured.description, "can retreat");
  EXPECT_DOUBLE_EQ(captured.retreat.pose.position.z, .35);
  EXPECT_FALSE(preview.take(ros::Time(11), captured));
}

TEST(TimeoutPreview, NoReplayAfterSuccessCancellationOrNewGoal) {
  TimeoutPreview preview;
  TimeoutGoal goal;
  EXPECT_FALSE(preview.take(ros::Time(2), goal));
  preview.begin(goal, ros::Time(1));
  preview.finish(true, ros::Time(3));
  EXPECT_FALSE(preview.take(ros::Time(2), goal));
  preview.begin(goal, ros::Time(4));
  preview.clear();
  EXPECT_FALSE(preview.take(ros::Time(5), goal));
  preview.begin(goal, ros::Time(6));
  preview.finish(false, ros::Time(8));
  preview.begin(goal, ros::Time(10));
  EXPECT_FALSE(preview.take(ros::Time(7), goal));
  EXPECT_TRUE(preview.take(ros::Time(11), goal));
}

TEST(TimeoutPreview, ReplansFromMeasuredStateAndAuditsWithoutExecution) {
  auto urdf=urdf::parseURDF(R"(<robot name="test">
    <link name="base"/><link name="tcp"/>
    <joint name="slide" type="prismatic"><parent link="base"/><child link="tcp"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="0.5" effort="10" velocity="1"/></joint></robot>)");
  ASSERT_TRUE(urdf);
  auto srdf=std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf,"<robot name='test'><group name='arm'><joint name='slide'/></group></robot>"));
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
  planning_scene::PlanningScene scene(model);
  scene.getCurrentStateNonConst().setVariablePosition("slide",0.01);
  moveit_msgs::PlanningScene msg;
  scene.getPlanningSceneMsg(msg);
  TimeoutGoal goal;
  goal.request.group_name = "arm";
  goal.retreat.header.frame_id = "base";
  goal.retreat.pose.orientation.w = 1;
  goal.retreat.pose.position.z = 0.3;
  goal.request.goal_constraints = {kinematic_constraints::constructGoalConstraints("tcp", goal.retreat)};
  sensor_msgs::JointState sample;
  sample.name = {"slide"};
  sample.position = {0.2};
  int cartesian_calls = 0, joint_calls = 0;
  double fraction = 1, first = 0.2, last = 0.3;
  auto path = [&]() {
    moveit_msgs::RobotTrajectory t;
    t.joint_trajectory.joint_names = sample.name;
    t.joint_trajectory.points.resize(2);
    t.joint_trajectory.points[0].positions = {first};
    t.joint_trajectory.points[1].positions = {last};
    return t;
  };
  auto cartesian = [&](moveit_msgs::GetCartesianPath& srv) {
    ++cartesian_calls;
    EXPECT_TRUE(srv.request.avoid_collisions);
    EXPECT_EQ(srv.request.start_state.joint_state.position, sample.position);
    EXPECT_DOUBLE_EQ(srv.request.waypoints.at(0).position.z, .3);
    srv.response.fraction = fraction;
    srv.response.solution = path();
    srv.response.error_code.val = moveit_msgs::MoveItErrorCodes::SUCCESS;
    return true;
  };
  auto joint = [&](moveit_msgs::GetMotionPlan& srv) {
    ++joint_calls;
    EXPECT_EQ(srv.request.motion_plan_request.start_state.joint_state.position, sample.position);
    EXPECT_EQ(srv.request.motion_plan_request.num_planning_attempts, 1);
    auto& result = srv.response.motion_plan_response;
    result.trajectory = path();
    result.error_code.val = moveit_msgs::MoveItErrorCodes::SUCCESS;
    return true;
  };
  auto plan = [&]() {
    moveit_msgs::DisplayTrajectory display;
    return planStoppedPath(model, msg, sample, goal, "arm", "tcp", .005, .01, cartesian, joint, display);
  };
  EXPECT_GT(plan(), 2u);
  fraction = .9;
  EXPECT_THROW(plan(), std::runtime_error);
  fraction = 1;
  first = .01;
  EXPECT_THROW(plan(), std::runtime_error);
  first = .2;
  last = .25;
  EXPECT_THROW(plan(), std::runtime_error);
  last = .3;
  sample.position = {.3};
  EXPECT_EQ(plan(), 0u);
  sample.name = {"unknown"};
  EXPECT_THROW(plan(), std::runtime_error);
  sample.name = {"slide"};
  sample.position = {.2};
  msg.robot_state.attached_collision_objects.resize(1);
  EXPECT_THROW(plan(), std::runtime_error);
  msg.robot_state.attached_collision_objects.clear();
  goal.retreat = geometry_msgs::PoseStamped();
  EXPECT_GT(plan(), 2u);
  EXPECT_EQ(cartesian_calls, 4);
  EXPECT_EQ(joint_calls, 1);
}

int main(int argc, char** argv) {
  ros::Time::init();
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
