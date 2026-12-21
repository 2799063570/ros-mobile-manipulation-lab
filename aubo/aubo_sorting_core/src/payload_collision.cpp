#include <aubo_sorting_core/sorting_task.hpp>
#include <aubo_sorting_core/payload_collision.hpp>
#include <moveit_msgs/GetPlanningScene.h>

namespace aubo_sorting_core {
bool SortingTask::readPayloadScene(moveit_msgs::PlanningScene& scene) {
  moveit_msgs::GetPlanningScene srv;
  auto& mask=srv.request.components;
  mask.components=mask.ROBOT_STATE_ATTACHED_OBJECTS | mask.WORLD_OBJECT_NAMES;
  auto client=nh_.serviceClient<moveit_msgs::GetPlanningScene>("/get_planning_scene");
  if (!client.call(srv)) {
    setFailure("PAYLOAD_SCENE_FAILED","cannot read planning scene");
    return false;
  }
  scene=std::move(srv.response.scene);
  return true;
}

bool SortingTask::checkPayloadClear() {
  if (inspire_load_pending_) {
    setFailure("PAYLOAD_RECOVERY_REQUIRED","夹持状态待确认，请检查负载和落点，确认可释放后手动全开夹爪");
    return false;
  }
  if (!use_payload_collision_) return true;
  moveit_msgs::PlanningScene scene;
  if (!readPayloadScene(scene)) return false;
  if (payload_pending_ || payload::find(scene) || payload::inWorld(scene)) {
    setFailure("PAYLOAD_RECOVERY_REQUIRED","check retained load and scene before manual gripper release");
    return false;
  }
  return true;
}

bool SortingTask::attachForLift(const moveit_msgs::CollisionObject& box,
                                moveit_msgs::AttachedCollisionObject& restore_after_lift) {
  const auto state=arm_->getCurrentState(2.0);
  if (!state) {
    setFailure("PAYLOAD_SCENE_FAILED","no current robot state after closing");
    return false;
  }
  const Eigen::Isometry3d tcp_from_target=state->getGlobalLinkTransform(end_effector_link_).inverse() *
      state->getGlobalLinkTransform(target_frame_);
  if (!tcp_from_target.matrix().allFinite()) {
    setFailure("PAYLOAD_SCENE_FAILED","invalid measured TCP transform");
    return false;
  }
  // A resting box touches sorting_table exactly. Keep the full dimensions and
  // the table collision check, with only 0.5 mm separation for vertical lift.
  const double bottom=box.pose.position.z-box.primitives.front().dimensions[2]/2;
  const double offset=std::max(0.0,table_z_+0.0005-bottom);
  if (offset>0)
    restore_after_lift=payload::attach(box,tcp_from_target,end_effector_link_,payload_touch_links_);
  return applyPayload(payload::attach(box,tcp_from_target,end_effector_link_,payload_touch_links_,offset));
}

bool SortingTask::applyPayload(const moveit_msgs::AttachedCollisionObject& item) {
  return runExperimentStage("payload_attach",item.object.id,[&] {
    moveit_msgs::PlanningScene scene;
    if (!scene_.applyAttachedCollisionObject(item) || !readPayloadScene(scene) ||
        !payload::matches(scene,item)) {
      setFailure("PAYLOAD_SCENE_FAILED","cannot confirm carried collision box on TCP");
      return false;
    }
    payload_=item;
    const auto& size=item.object.primitives.front().dimensions;
    ROS_INFO("Attached %s to %s: %.1f x %.1f x %.1f mm",item.object.id.c_str(),
             item.link_name.c_str(),size[0]*1000,size[1]*1000,size[2]*1000);
    experimentEvent("payload_geometry","payload_attach",item.link_name,"confirmed",0,0,0,
        [&](std::ostream& out) {
          out << ",\"dimensions_m\":[" << size[0] << "," << size[1] << "," << size[2] << "]";
        });
    return !stop_requested_.load();
  });
}

bool SortingTask::releasePayload() {
  if (!use_payload_collision_) return true;
  return runExperimentStage("payload_detach",payload::ID,[&] {
    moveit_msgs::PlanningScene scene;
    if (!readPayloadScene(scene)) return false;
    const auto* attached=payload::find(scene);
    if (attached && attached->link_name!=end_effector_link_) {
      setFailure("PAYLOAD_SCENE_FAILED","unexpected attachment link");
      return false;
    }
    if (attached || payload::inWorld(scene)) {
      auto diff=payload::removal(end_effector_link_);
      if (!attached) diff.robot_state.attached_collision_objects.clear();
      if (!scene_.applyPlanningScene(diff) || !readPayloadScene(scene) ||
          payload::find(scene) || payload::inWorld(scene)) {
        setFailure("PAYLOAD_SCENE_FAILED","cannot confirm payload removal");
        return false;
      }
    }
    payload_pending_=false;
    payload_=moveit_msgs::AttachedCollisionObject();
    return true;
  });
}
}  // namespace aubo_sorting_core
