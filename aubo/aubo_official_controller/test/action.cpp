#include "joint_trajectory_action.h"
#include <actionlib/client/simple_action_client.h>
#include <gtest/gtest.h>
#include <limits>

namespace
{
using namespace aubo_official;
using Client = actionlib::SimpleActionClient<control_msgs::FollowJointTrajectoryAction>;
using State = actionlib::SimpleClientGoalState;
using Goal = control_msgs::FollowJointTrajectoryGoal;

class OfficialAction : public testing::Test
{
protected:
    ros::NodeHandle nh;
    Values position{}, velocity{};
    int stops = 0;
    std::unique_ptr<JointTrajectoryAction> server;
    Client client{nh,"aubo_i5_controller/follow_joint_trajectory",true};
    Goal goal;

    void SetUp() override
    {
        Limits limits;
        limits.lower.fill(-1.0);
        limits.upper.fill(1.0);
        limits.velocity.fill(.35);
        limits.acceleration.fill(.4);
        limits.path.fill(.15);
        limits.goal.fill(.002);
        limits.stopped_velocity = .05;
        limits.goal_time = 2;
        server.reset(new JointTrajectoryAction(nh, {"a","b","c","d","e","f"}, limits, position,
                                               [this]{ ++stops; }));
        server->update(ros::Time::now(), position, velocity);
        for (int i=0; i<500 && !client.isServerConnected(); ++i)
        {
            ros::spinOnce();
            ros::WallDuration(.005).sleep();
        }
        ASSERT_TRUE(client.isServerConnected());
        goal.trajectory.joint_names = {"f","b","c","d","e","a"};
        Point p;
        p.positions.resize(axes);
        p.velocities.resize(axes);
        p.accelerations.resize(axes);
        p.time_from_start = ros::Duration(.2);
        goal.trajectory.points.push_back(p);
        p.positions[0] = .05;
        p.time_from_start = ros::Duration(1.2);
        goal.trajectory.points.push_back(p);
    }

    void waitFor(const State& expected)
    {
        for (int i = 0; i < 500 && client.getState() != expected; ++i)
        {
            ros::spinOnce();
            ros::WallDuration(.002).sleep();
        }
        ASSERT_EQ(expected, client.getState());
    }

    void tick(int count, bool follow=true)
    {
        for (int i=0; i<count; ++i)
        {
            server->update(ros::Time::now(), position, velocity);
            if (follow) position = server->command();
        }
    }
};

TEST_F(OfficialAction, ReordersJointsHonorsStartDelayAndDuration)
{
    client.sendGoal(goal);
    waitFor(State::ACTIVE);
    tick(41);
    EXPECT_EQ(0, position[5]);
    tick(100);
    EXPECT_NEAR(.025, position[5], 1e-10);
    EXPECT_EQ(0, position[0]);
    tick(99);
    EXPECT_TRUE(client.getState() == State::ACTIVE);
    tick(1);
    waitFor(State::SUCCEEDED);
    EXPECT_DOUBLE_EQ(.05, position[5]);
    EXPECT_EQ(0, stops);
}

TEST_F(OfficialAction, RejectsBadInputsBeforeMoving)
{
    for (int i=0; i<7; ++i)
    {
        Goal bad = goal;
        Point& p = bad.trajectory.points.back();
        if (i==0) p.positions.clear();
        if (i==1) bad.trajectory.joint_names[2]="a";
        if (i==2) p.positions[1]=std::numeric_limits<double>::quiet_NaN();
        if (i==3) p.time_from_start=ros::Duration(.2);
        if (i==4) bad.trajectory.points.front().positions[0]=.1;
        if (i==5) p.positions[1]=2.;
        if (i==6) p.time_from_start=ros::Duration(.3); // overspeed between valid waypoints
        client.sendGoal(bad);
        waitFor(State::REJECTED);
        if (i == 6)
        {
            ASSERT_TRUE(client.getResult());
            const auto& reason = client.getResult()->error_string;
            EXPECT_NE(std::string::npos, reason.find("f at t="));
            EXPECT_NE(std::string::npos, reason.find("acceleration_rad_s2="));
            EXPECT_NE(std::string::npos, reason.find("limit=0.4"));
        }
        tick(5);
        EXPECT_EQ(Values{}, position);
    }
    EXPECT_EQ(0, stops);
}

TEST_F(OfficialAction, CancelStopsBeforeNextCommandAndLatches)
{
    goal.trajectory.points.front().time_from_start = ros::Duration();
    client.sendGoal(goal);
    waitFor(State::ACTIVE);
    tick(100);
    client.cancelGoal();
    waitFor(State::PREEMPTED);
    const auto hold = position;
    tick(100);
    EXPECT_EQ(hold, position);
    EXPECT_EQ(1, stops);
    client.sendGoal(goal);
    waitFor(State::REJECTED);
}

TEST_F(OfficialAction, TrackingErrorDoesNotForwardFailingPoint)
{
    client.sendGoal(goal);
    waitFor(State::ACTIVE);
    tick(80);
    const auto hold = position;
    position[3]=.16;
    tick(1);
    waitFor(State::ABORTED);
    EXPECT_EQ(hold, server->command());
    EXPECT_EQ(1, stops);
    EXPECT_EQ(Result::PATH_TOLERANCE_VIOLATED, client.getResult()->error_code);
}

TEST_F(OfficialAction, RequiresMeasuredArrival)
{
    client.sendGoal(goal);
    waitFor(State::ACTIVE);
    tick(650, false);
    waitFor(State::ABORTED);
    EXPECT_EQ(1, stops);
    EXPECT_EQ(Result::GOAL_TOLERANCE_VIOLATED, client.getResult()->error_code);
}
}  // namespace

int main(int argc, char** argv)
{
    ros::init(argc,argv,"official_action_test");
    testing::InitGoogleTest(&argc,argv);
    return RUN_ALL_TESTS();
}
