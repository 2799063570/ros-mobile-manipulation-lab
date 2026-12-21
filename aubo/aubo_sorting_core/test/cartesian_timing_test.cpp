#include "../src/cartesian_timing.hpp"
#include <gtest/gtest.h>

namespace {
using aubo_sorting_core::retimeCartesianSpline;
using Path = trajectory_msgs::JointTrajectory;
namespace spline = aubo_moveit_config::spline_dynamics;

Path samplePath() {
  Path path;
  path.joint_names = {"shoulder_joint"};
  // The endpoint derivatives are legal but the interior peak is 0.577 rad/s².
  for (int i=0; i<2; ++i) {
    trajectory_msgs::JointTrajectoryPoint p;
    p.positions = {i*.001};
    p.velocities = {0.};
    p.accelerations = {0.};
    p.time_from_start = ros::Duration(i*.1);
    path.points.push_back(p);
  }
  return path;
}

TEST(CartesianTiming, LimitsBetweenWaypointsAndPreservesGeometry) {
  auto path = samplePath();
  path.points.back().accelerations = {.02};
  const auto before = spline::quintic(0.,0.,0.,.001,0.,.02,.1);
  EXPECT_GT(spline::peaks(before,.1)[1], .4);
  const auto scale = retimeCartesianSpline(path, {{.35,.4}});
  EXPECT_GT(scale, 1.);
  const auto& p = path.points.back();
  EXPECT_DOUBLE_EQ(.2, path.points.front().time_from_start.toSec());
  double dt = (p.time_from_start-path.points.front().time_from_start).toSec();
  auto after = spline::quintic(0.,0.,0.,p.positions[0],p.velocities[0],p.accelerations[0],dt);
  EXPECT_LE(spline::peaks(after,dt)[1], .4);
  for (double u : {0.,.25,.5,.75,1.})
    EXPECT_NEAR(spline::evaluate(before,u),spline::evaluate(after,u),1e-11);
}

TEST(CartesianTiming, DoesNotShortenValidTimingOrDelay) {
  auto path = samplePath();
  path.points[0].time_from_start = ros::Duration(.3);
  path.points[1].time_from_start = ros::Duration(.7);
  EXPECT_EQ(1., retimeCartesianSpline(path, {{.35,.4}}));
  EXPECT_EQ(ros::Duration(.3), path.points.front().time_from_start);
  EXPECT_EQ(ros::Duration(.7), path.points.back().time_from_start);
}

TEST(CartesianTiming, RejectsInvalidInputs) {
  auto path = samplePath();
  EXPECT_THROW(retimeCartesianSpline(path, {{.35,0.}}), std::invalid_argument);
  path.points.back().time_from_start = ros::Duration(0);
  EXPECT_THROW(retimeCartesianSpline(path, {{.35,.4}}), std::invalid_argument);
  path.points.front().velocities.clear();
  EXPECT_THROW(retimeCartesianSpline(path, {{.35,.4}}), std::invalid_argument);
}
}  // namespace
