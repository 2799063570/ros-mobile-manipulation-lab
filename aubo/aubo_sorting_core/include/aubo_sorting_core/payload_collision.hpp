#pragma once
#include <aubo_perception/DetectedObject.h>
#include <aubo_sorting_core/footprint.hpp>
#include <moveit_msgs/PlanningScene.h>
#include <tf2_eigen/tf2_eigen.h>
#include <limits>
#include <set>

namespace aubo_sorting_core {
namespace payload {
constexpr char ID[] = "sorting_carried_object";

// Project the measured quadrilateral onto the short and long axes. Retain
// perspective skew and any offset between the detected centre and the TCP.
inline bool makeBox(const aubo_perception::DetectedObject& d, double padding, double table_z,
                    moveit_msgs::CollisionObject& box) {
  if (!d.depth_valid || !d.grasp_geometry_valid || d.footprint.points.size()!=4 ||
      !std::isfinite(d.grasp_angle) || !std::isfinite(d.object_height) || d.object_height<=0 ||
      !std::isfinite(d.grasp_width) || d.grasp_width<=0 ||
      !std::isfinite(padding) || padding<0 || !std::isfinite(table_z)) return false;
  const auto& p=d.pose.position;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
  const Eigen::Rotation2Dd rot(d.grasp_angle);
  Eigen::Vector2d hi=Eigen::Vector2d::Constant(-std::numeric_limits<double>::infinity());
  Eigen::Vector2d lo=-hi;
  // Queue centre Z is smoothed across frames. Use the projected surface and
  // thickness from the same detection so that jitter cannot sink the box.
  const double surface=d.footprint.points.front().z;
  if (surface-d.object_height<table_z-1e-6) return false;
  Footprint corners;
  for (const auto& c:d.footprint.points) {
    if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z) || std::abs(c.z-surface)>1e-4) return false;
    corners.push_back({{c.x,c.y}});
    const Eigen::Vector2d q=rot.inverse()*Eigen::Vector2d(c.x,c.y);
    lo=lo.cwiseMin(q);
    hi=hi.cwiseMax(q);
  }
  const double area=signedArea(corners);
  if (std::abs(area)<1e-10) return false;
  for (int i=0;i<4;++i)
    if (cross2(corners[i],corners[(i+1)%4],corners[(i+2)%4])*area<=0) return false;
  const Eigen::Vector2d center=rot*((lo+hi)/2);
  const Eigen::Vector2d size=(hi-lo).array()+2*padding;
  if (!size.allFinite() || size.minCoeff()<=0) return false;
  box=moveit_msgs::CollisionObject();
  box.id=ID;
  box.operation=box.ADD;
  box.pose.position.x=center.x();
  box.pose.position.y=center.y();
  box.pose.position.z=surface-d.object_height/2.0;
  box.pose.orientation.z=std::sin(d.grasp_angle/2.0);
  box.pose.orientation.w=std::cos(d.grasp_angle/2.0);
  shape_msgs::SolidPrimitive shape;
  shape.type=shape.BOX;
  shape.dimensions={size.x(),size.y(),d.object_height};
  box.primitives.push_back(shape);
  box.primitive_poses.resize(1);
  box.primitive_poses[0].orientation.w=1;
  return true;
}

inline moveit_msgs::AttachedCollisionObject attach(const moveit_msgs::CollisionObject& box,
    const Eigen::Isometry3d& tcp_from_target, const std::string& link,
    const std::vector<std::string>& fingers, double lift_offset=0) {
  moveit_msgs::AttachedCollisionObject item;
  item.link_name=link;
  item.touch_links=fingers;
  item.object=box;
  item.object.header.frame_id=link;
  Eigen::Isometry3d pose;
  tf2::fromMsg(box.pose,pose);
  pose.translation().z()+=lift_offset;
  const Eigen::Isometry3d relative=tcp_from_target*pose;
  item.object.pose=tf2::toMsg(relative);
  return item;
}

inline const moveit_msgs::AttachedCollisionObject* find(const moveit_msgs::PlanningScene& scene) {
  for (const auto& item:scene.robot_state.attached_collision_objects)
    if (item.object.id==ID) return &item;
  return nullptr;
}
inline bool inWorld(const moveit_msgs::PlanningScene& scene) {
  for (const auto& item:scene.world.collision_objects) if (item.id==ID) return true;
  return false;
}
inline bool matches(const moveit_msgs::PlanningScene& scene,
                    const moveit_msgs::AttachedCollisionObject& expected) {
  const auto* item=find(scene);
  if (!item || inWorld(scene) || item->link_name!=expected.link_name ||
      item->object.header.frame_id!=expected.link_name || item->object.primitives.size()!=1 ||
      item->object.primitive_poses.size()!=1 || expected.object.primitives.size()!=1 ||
      item->object.primitives[0].type!=shape_msgs::SolidPrimitive::BOX ||
      item->object.primitives[0].dimensions!=expected.object.primitives[0].dimensions) return false;
  std::set<std::string> links(item->touch_links.begin(),item->touch_links.end());
  links.erase(item->link_name);
  if (links!=std::set<std::string>(expected.touch_links.begin(),expected.touch_links.end())) return false;
  Eigen::Isometry3d actual,primitive,wanted;
  tf2::fromMsg(item->object.pose,actual);
  tf2::fromMsg(item->object.primitive_poses[0],primitive);
  tf2::fromMsg(expected.object.pose,wanted);
  return (actual*primitive).matrix().isApprox(wanted.matrix(),1e-6);
}

inline moveit_msgs::PlanningScene removal(const std::string& link) {
  moveit_msgs::PlanningScene diff;
  diff.is_diff=diff.robot_state.is_diff=true;
  moveit_msgs::AttachedCollisionObject item;
  item.link_name=link;
  item.object.id=ID;
  item.object.operation=item.object.REMOVE;
  diff.robot_state.attached_collision_objects.push_back(item);
  // Detach can reinsert a world object at the TCP. The final resting pose
  // after dropping into the bin is unknown. Do not leave a phantom there.
  diff.world.collision_objects.push_back(item.object);
  return diff;
}
}  // namespace payload
}  // namespace aubo_sorting_core
