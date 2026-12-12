#pragma once

#include <ros/ros.h>
#include <ros/service.h>

namespace aubo_thesis_experiments
{
inline bool waitForMoveIt()
{
  ros::NodeHandle private_nh("~");
  if (!private_nh.param("wait_for_moveit", false))
    return ros::ok();

  std::string scene_service;
  private_nh.param<std::string>("planning_scene_service", scene_service, "/get_planning_scene");
  ROS_INFO_STREAM("Waiting for MoveIt robot description and " << scene_service);
  while (ros::ok())
  {
    if (ros::param::has("/robot_description") &&
        ros::param::has("/robot_description_semantic") &&
        ros::service::exists(scene_service, false))
      return true;
    ros::WallDuration(0.5).sleep();
  }
  return false;
}
}  // namespace aubo_thesis_experiments
