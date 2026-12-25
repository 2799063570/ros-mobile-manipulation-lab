#include <aubo_sorting_core/payload_collision.hpp>
#include <aubo_sorting_core/trajectory_audit.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <urdf_parser/urdf_parser.h>
#include <gtest/gtest.h>

namespace {
using namespace aubo_sorting_core;

aubo_perception::DetectedObject bottle() {
  aubo_perception::DetectedObject d;
  d.depth_valid=d.grasp_geometry_valid=true;
  d.grasp_angle=0.6;
  d.grasp_width=0.06;
  d.object_height=0.06;
  d.pose.position.x=0.3;
  d.pose.position.y=-0.6;
  d.pose.position.z=0.03;
  for (const double x:{-0.03,0.03}) {
    for (const double y:{x<0 ? -0.10 : 0.10,x<0 ? 0.10 : -0.10}) {
      const Eigen::Vector2d p=Eigen::Rotation2Dd(d.grasp_angle)*Eigen::Vector2d(x,y);
      geometry_msgs::Point32 point;
      point.x=p.x()+0.3;
      point.y=p.y()-0.6;
      point.z=0.06;
      d.footprint.points.push_back(point);
    }
  }
  return d;
}

TEST(Payload, ProjectionAndMeasuredTcp) {
  moveit_msgs::CollisionObject box;
  ASSERT_TRUE(payload::makeBox(bottle(),0.003,0,box));
  EXPECT_NEAR(box.primitives[0].dimensions[0],0.066,1e-6);
  EXPECT_NEAR(box.primitives[0].dimensions[1],0.206,1e-6);
  EXPECT_NEAR(box.primitives[0].dimensions[2],0.060,1e-6);
  Eigen::Isometry3d tcp=Eigen::Isometry3d::Identity();
  tcp.translation()<<0.301,-0.605,0.06;
  tcp.rotate(Eigen::AngleAxisd(std::acos(-1.),Eigen::Vector3d::UnitX()));
  auto item=payload::attach(box,tcp.inverse(),"tcp",{"finger"});
  EXPECT_NEAR(item.object.pose.position.x,-0.001,1e-6);
  EXPECT_NEAR(item.object.pose.position.y,-0.005,1e-6);
  EXPECT_NEAR(item.object.pose.position.z,0.03,1e-6);
}

TEST(Payload, RejectBadGeometry) {
  moveit_msgs::CollisionObject box;
  auto d=bottle();
  d.depth_valid=false;
  EXPECT_FALSE(payload::makeBox(d,0,0,box));
  d=bottle(); d.footprint.points.clear();
  EXPECT_FALSE(payload::makeBox(d,0,0,box));
  d=bottle(); d.footprint.points[0].x=NAN;
  EXPECT_FALSE(payload::makeBox(d,0,0,box));
  d=bottle(); d.object_height=0;
  EXPECT_FALSE(payload::makeBox(d,0,0,box));
  d=bottle(); d.footprint.points[1]=d.footprint.points[2];
  EXPECT_FALSE(payload::makeBox(d,0,0,box));
  EXPECT_FALSE(payload::makeBox(bottle(),0,0.02,box));
}

TEST(Payload, ThicknessAndSurfaceUseSameFrameDespiteCenterSmoothing) {
  auto d=bottle();
  d.pose.position.z=0.028;
  moveit_msgs::CollisionObject box;
  ASSERT_TRUE(payload::makeBox(d,0,0,box));
  EXPECT_NEAR(box.pose.position.z,0.03,1e-6);
  for (auto& c:d.footprint.points) c.z+=0.07;
  ASSERT_TRUE(payload::makeBox(d,0,0,box));
  EXPECT_NEAR(box.pose.position.z,0.10,1e-6);
  EXPECT_NEAR(box.primitives[0].dimensions[2],0.06,1e-6);
}
}  // namespace

TEST(Payload, MoveItChecksCarriedVolumeAndRemovesOnlyOurBox) {
  using namespace aubo_sorting_core;
  auto urdf=urdf::parseURDF(R"(<robot name="test">
    <link name="base"/><link name="tcp"/><link name="finger">
    <collision><geometry><box size="0.01 0.01 0.01"/></geometry></collision></link>
    <joint name="slide" type="prismatic"><parent link="base"/><child link="tcp"/>
    <origin xyz="0.3 -0.6 0.03"/><axis xyz="1 0 0"/><limit lower="0" upper="0.5" effort="10" velocity="1"/></joint>
    <joint name="fixed" type="fixed"><parent link="tcp"/><child link="finger"/></joint></robot>)");
  ASSERT_TRUE(urdf);
  auto srdf=std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf,"<robot name='test'><group name='arm'><joint name='slide'/></group></robot>"));
  planning_scene::PlanningScene scene(std::make_shared<moveit::core::RobotModel>(urdf,srdf));
  auto& state=scene.getCurrentStateNonConst();
  state.setVariablePosition("slide",0);
  state.update();
  moveit_msgs::CollisionObject box;
  ASSERT_TRUE(payload::makeBox(bottle(),0.003,0,box));
  const Eigen::Isometry3d inv=state.getGlobalLinkTransform("tcp").inverse();
  const auto item=payload::attach(box,inv,"tcp",{"finger"});
  auto obstacle=box;
  obstacle.id="bin_wall";
  obstacle.header.frame_id="base";
  obstacle.primitives[0].dimensions={0.01,0.01,0.02};
  obstacle.pose.position.x+=0.25-0.08*std::sin(0.6);
  obstacle.pose.position.y+=0.08*std::cos(0.6);
  ASSERT_TRUE(scene.processCollisionObjectMsg(obstacle));
  ASSERT_TRUE(scene.processAttachedCollisionObjectMsg(payload::attach(box,inv,"tcp",{"finger"},0.0005)));
  ASSERT_TRUE(scene.processAttachedCollisionObjectMsg(item));
  moveit_msgs::PlanningScene snapshot;
  moveit_msgs::PlanningSceneComponents mask;
  mask.components=mask.ROBOT_STATE_ATTACHED_OBJECTS | mask.WORLD_OBJECT_NAMES;
  scene.getPlanningSceneMsg(snapshot,mask);
  ASSERT_TRUE(payload::matches(snapshot,item));
  EXPECT_FALSE(payload::matches(snapshot,payload::attach(box,inv,"tcp",{"finger"},0.001)));
  EXPECT_FALSE(scene.isStateColliding());
  // A joint-only start state must not erase the attached box during audit.
  moveit_msgs::RobotState start;
  moveit::core::robotStateToRobotStateMsg(state,start,false);
  moveit_msgs::RobotTrajectory trajectory;
  trajectory.joint_trajectory.joint_names={"slide"};
  trajectory.joint_trajectory.points.resize(1);
  trajectory.joint_trajectory.points[0].positions={0.45};
  scene.getPlanningSceneMsg(snapshot);
  planning_scene::PlanningScene frozen(scene.getRobotModel());
  ASSERT_TRUE(frozen.setPlanningSceneMsg(snapshot));
  const auto audit=auditTrajectory(frozen,start,trajectory,"arm",0.01);
  EXPECT_FALSE(audit.valid);
  EXPECT_EQ(0,audit.segment);
  EXPECT_FALSE(audit.interior_collision);
  EXPECT_FALSE(audit.retryable_path); // gap from actual state to first waypoint
  EXPECT_NE(std::string::npos,audit.reason.find("bin_wall"));
  EXPECT_NE(std::string::npos,audit.reason.find(payload::ID));
  auto path=trajectory;
  path.joint_trajectory.points.insert(path.joint_trajectory.points.begin(),trajectory.joint_trajectory.points.front());
  path.joint_trajectory.points.front().positions={0.0};
  const auto interior=auditTrajectory(frozen,start,path,"arm",0.01);
  EXPECT_FALSE(interior.valid);
  EXPECT_TRUE(interior.retryable_path);
  EXPECT_TRUE(interior.interior_collision);
  EXPECT_EQ(1,interior.segment);
  EXPECT_NE(std::string::npos,interior.reason.find("sample="));
  state.setVariablePosition("slide",0.25);
  state.update();
  ASSERT_TRUE(scene.isStateColliding());
  ASSERT_TRUE(scene.setPlanningSceneDiffMsg(payload::removal("tcp")));
  scene.getPlanningSceneMsg(snapshot);
  EXPECT_FALSE(payload::inWorld(snapshot));
  EXPECT_FALSE(payload::find(snapshot));
  EXPECT_TRUE(scene.getWorld()->hasObject("bin_wall"));
  EXPECT_FALSE(scene.isStateColliding());
  EXPECT_TRUE(auditTrajectory(scene,start,trajectory,"arm",0.01).valid);
  moveit_msgs::Constraints constraint;
  constraint.joint_constraints.resize(1);
  auto& limit=constraint.joint_constraints.front();
  limit.joint_name="slide";
  limit.position=0.;
  limit.tolerance_above=.25;
  limit.tolerance_below=.01;
  limit.weight=1.;
  const auto constrained=auditTrajectory(scene,start,path,"arm",.01,constraint);
  EXPECT_FALSE(constrained.valid);
  EXPECT_TRUE(constrained.retryable_path);
  EXPECT_FALSE(constrained.interior_collision);
  EXPECT_NE(std::string::npos,constrained.reason.find("path constraint slide="));
  path.joint_trajectory.points.back().positions={.255};
  const auto endpoint=auditTrajectory(scene,start,path,"arm",.01,constraint);
  EXPECT_FALSE(endpoint.valid);
  EXPECT_FALSE(endpoint.retryable_path);
  EXPECT_NE(std::string::npos,endpoint.reason.find("invalid endpoint"));
  path.joint_trajectory.points.back().positions={.60};
  const auto bounds=auditTrajectory(scene,start,path,"arm",.01);
  EXPECT_FALSE(bounds.valid);
  EXPECT_FALSE(bounds.retryable_path);
  EXPECT_NE(std::string::npos,bounds.reason.find("joint bounds slide="));
  start.joint_state.position.front()=.35;
  const auto bad_start=auditTrajectory(scene,start,path,"arm",.01,constraint);
  EXPECT_FALSE(bad_start.valid);
  EXPECT_FALSE(bad_start.retryable_path);
  EXPECT_NE(std::string::npos,bad_start.reason.find("invalid start"));
}

int main(int argc,char** argv) {
  ros::Time::init();
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
