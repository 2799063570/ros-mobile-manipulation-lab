#include <aubo_sorting_core/transfer_choice.hpp>
#include <gtest/gtest.h>

namespace {
using namespace aubo_sorting_core;
trajectory_msgs::JointTrajectory path(double seconds, double elbow, double wrist=0) {
  trajectory_msgs::JointTrajectory t;
  t.joint_names={"foreArm_joint","wrist1_joint","wrist2_joint"};
  t.points.resize(3);
  t.points[0].positions={-1.67,-.16,-1.57};
  t.points[1].positions={(-1.67+elbow)/2,wrist,-1.57};
  t.points[2].positions={elbow,-.18,-1.57};
  t.points[1].time_from_start=ros::Duration(seconds/2);
  t.points[2].time_from_start=ros::Duration(seconds);
  return t;
}

TEST(TransferChoice, UsesActualTimeIncludingPlanningCost) {
  const auto long_path=path(18,1.29);
  EXPECT_TRUE(transfer::prefer(long_path,path(8,-1.29),.2,1.2));
  EXPECT_FALSE(transfer::prefer(long_path,path(17.6,-1.29),.2,1.2));
  EXPECT_FALSE(transfer::prefer(long_path,path(19,-1.29),.1,1.2));
  EXPECT_FALSE(transfer::prefer(long_path,path(9,2.8),.2,1.2));
}

TEST(TransferChoice, ChecksIntermediateWristEvenWhenTravelIsShorter) {
  const auto baseline=path(20,2.5);
  const auto unsafe=path(4,-1.29,1.21);
  ASSERT_LT(transfer::travel(unsafe),transfer::travel(baseline));
  EXPECT_TRUE(transfer::prefer(baseline,path(4,-1.29,1.2),.2,1.2));
  EXPECT_FALSE(transfer::prefer(baseline,unsafe,.2,1.2));
}

TEST(TransferChoice, RejectsInvalidSearchTimesAndMalformedPaths) {
  const auto baseline=path(20,1.2);
  EXPECT_FALSE(transfer::prefer(baseline,path(4,-1.29),NAN,1.2));
  EXPECT_FALSE(transfer::prefer(baseline,path(4,-1.29),-.2,1.2));
  auto bad=path(6,-1.29);
  bad.points[1].positions[0]=NAN;
  EXPECT_FALSE(transfer::prefer(baseline,bad,0,1.2));
  bad=path(6,-1.29);
  bad.points[1].time_from_start=bad.points.back().time_from_start;
  EXPECT_FALSE(transfer::prefer(baseline,bad,0,1.2));
  bad=path(6,-1.29);
  bad.joint_names[0]="different_joint";
  EXPECT_FALSE(transfer::prefer(baseline,bad,0,1.2));
  bad.points.clear();
  EXPECT_FALSE(transfer::prefer(baseline,bad,0,1.2));
}
}
int main(int argc,char** argv) {
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
