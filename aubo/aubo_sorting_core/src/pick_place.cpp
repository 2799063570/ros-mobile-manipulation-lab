#include <aubo_sorting_core/sorting_task.hpp>
#include "task_utils.hpp"
#include <aubo_sorting_core/placement_height.hpp>
#include <aubo_sorting_core/gripper_height.hpp>
#include <aubo_sorting_core/object_support.hpp>
#include <aubo_sorting_core/payload_collision.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>

namespace aubo_sorting_core
{
using detail::wallSleep;

bool SortingTask::pickAndPlaceImpl(const aubo_perception::DetectedObject& detected)
{
  // Only a failed pick/place owns attachment cleanup. Other operations cannot release it.
  bool completed = false;
  bool attachment_attempted = false;
  const auto cleanup = [this, &completed, &attachment_attempted](void*) {
    if (!completed && attachment_attempted)
      releaseAttachedObjectNoWait();
  };
  std::unique_ptr<void, decltype(cleanup)> attachment_guard(this, cleanup);
  const std::string category = objectCategory(detected);
  const double object_x = detected.pose.position.x + grasp_offset_x_;// 抓取偏移值
  const double object_y = detected.pose.position.y + grasp_offset_y_;// 抓取偏移值
  const double height = detected.object_height > 0.0 ? detected.object_height : object_height_;
  const double expected_center = table_z_ + 0.5 * height;
  const double center_z = height_mode_ == "depth" ? detected.pose.position.z : expected_center;
  double close_command = gripper_closed_;
  if (!std::isfinite(object_x) || !std::isfinite(object_y) || !std::isfinite(center_z) ||
      !std::isfinite(height) || height <= 0.0 ||
      (height_mode_ == "depth" && (!detected.depth_valid ||
       !validObjectSupport(center_z, height, table_z_, height_tolerance_, allow_stacked_objects_))) ||
      ((use_detected_angle_ || use_detected_width_) && !detected.grasp_geometry_valid) ||
      (use_detected_angle_ && !std::isfinite(detected.grasp_angle)))
  {
    setFailure("DETECTION_FAILED", "invalid or unvalidated grasp geometry/height");
    return false;
  }
  moveit_msgs::CollisionObject box;
  if (use_payload_collision_ && !payload::makeBox(detected,payload_xy_padding_,table_z_,box)) {
    setFailure("DETECTION_FAILED","invalid footprint, thickness or support for carried collision box");
    return false;
  }
  if (use_detected_width_)
  {
    const double opening = detected.grasp_width * width_close_scale_;
    if (!std::isfinite(opening) || detected.grasp_width <= 0.0 ||
        detected.grasp_width > gripper_width_open_ || opening < gripper_width_closed_ || opening > gripper_width_open_)
    {
      setFailure("DETECTION_FAILED", "object width outside calibrated gripper range");
      return false;
    }
    // 米制窄边乘闭合系数，再按实测两端开口换算为关节位置。
    close_command = gripper_open_ + (gripper_width_open_ - opening) /
        (gripper_width_open_ - gripper_width_closed_) * (gripper_closed_ - gripper_open_);
  }
  double grasp_z;
  double tcp_center_offset;
  double stacked_z_correction;
  try
  {
    tcp_center_offset=graspCenterOffset(height,grasp_height_offset_,grasp_surface_inset_,
                                       grasp_height_reference_=="surface");
    stacked_z_correction=stackedGraspOffset(center_z,height,table_z_,stacked_support_min_height_,
                                           stacked_grasp_offset_z_,height_mode_=="depth" && allow_stacked_objects_);
    tcp_center_offset+=stacked_z_correction;
    grasp_z=gripperDescentHeight(center_z+tcp_center_offset,table_z_,minimum_gripper_height_,
                                table_z_+std::min(pregrasp_height_,lift_min_height_));
  }
  catch (const std::invalid_argument& error)
  {
    setFailure("DETECTION_FAILED", error.what());
    return false;
  }
  // 短边为夹爪闭合方向；grasp_rpy.yaw 用于补偿 TCP 与夹爪轴的标定偏差。
  active_grasp_angle_ = use_detected_angle_ ? detected.grasp_angle : 0.0;
  const auto reset_angle = [this](void*) { active_grasp_angle_ = 0.0; };
  std::unique_ptr<void, decltype(reset_angle)> angle_guard(this, reset_angle);
  const double preplace_z = table_z_ + preplace_height_;// 放置前及放置后的退离高度
  double place_z;
  try
  {
    place_z = placementHeight(expected_center + tcp_center_offset + place_clearance_,
                              std::max(minimum_place_z_,table_z_+minimum_gripper_height_), preplace_z);
  }
  catch (const std::invalid_argument& error)
  {
    setFailure("CONFIGURATION_FAILED", error.what());
    return false;  // Reject an invalid approach/release height before grasping.
  }
  ROS_INFO("Picking %s at [%.3f, %.3f, %.3f]", category.c_str(), object_x, object_y, grasp_z);
  ROS_INFO("Pick Z reference=%s center=%.4f surface=%.4f stacked_correction=%+.4f TCP=%.4f m",
           grasp_height_reference_.c_str(),center_z,center_z+height/2,stacked_z_correction,grasp_z);

  if (!validateReservedTarget())
    return false;
  publishProgress("OPEN_GRIPPER", category);
  if (!commandGripper(gripper_open_))
    return false;
  publishProgress("PREGRASP", category);
  if (!moveToPose(makePose(object_x, object_y, table_z_ + pregrasp_height_),
                  category + " pre-grasp", true) ||
      !validateReservedTarget())
    return false;
  // The camera is most easily occluded and distorted during the vertical
  // approach, grasp and lift.  Keep receiving source heartbeats but do not let
  // these frames alter the instance queue.
  setQueueVisionPhase(QueueVisionPhase::MASKED);
  publishProgress("DESCEND", category);
  if (!cartesianTo(makePose(object_x, object_y, grasp_z), category + " grasp"))
    return false;
  const auto model = grasp_model_names_.find(category);// 根据类别查找抓取碰撞体名称
  std::string object_model_name =
      model == grasp_model_names_.end() ? category + "_block" : model->second;
  if (continuous_sorting_ && use_grasp_attachment_)
    object_model_name = "nearest:" + object_model_name;
  attachment_attempted = use_grasp_attachment_;
  publishProgress("GRASP", category);
  if (!setGraspAttachment(object_model_name, true))// 夹爪吸附目标物体
    return false;
  if (continuous_sorting_ && use_grasp_attachment_) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    object_model_name = attached_model_; // Plugin resolved the actual same-class model instance.
  }
  payload_pending_=use_payload_collision_;
  if (!commandGripper(close_command))// 夹爪闭合
  {
    setGraspAttachment(object_model_name, false);// 夹爪闭合失败 释放吸附
    return false;
  }
  // 夹爪夹紧后目标可能随手移动；此时才排除夹爪附近的检测，防止手中物体重新入队。
  grasp_secured_.store(true);
  moveit_msgs::AttachedCollisionObject transfer;
  if (use_payload_collision_ && !attachForLift(box,transfer)) return false;
  publishProgress("LIFT", category);
  if (!wallSleep(0.5, stop_requested_) ||
      !liftWithRecovery(object_x, object_y, category + " lift"))// 抬升到指定高度
    return false;

  if (!transfer.object.id.empty() && !applyPayload(transfer)) return false;
  // From the lifted pose to pre-place, cache other objects.  grasp_secured_
  // keeps the carried object and its camera-ray projection out of the queue.
  setQueueVisionPhase(QueueVisionPhase::COLLECT);

  const auto place = place_targets_.find(category);
  if (place == place_targets_.end())
  {
    ROS_ERROR_STREAM("No place target configured for category '" << category << "'");
    return false;
  }
  double place_x = 0.0;
  double place_y = 0.0;
  if (use_place_object_yaw_)
  {
    // Keep the detected grasp orientation through the lift. Rotate only on the
    // planned high transfer to pre-place, then hold it for descent and retreat.
    // The gripper closes across the object's short axis (long-axis yaw + pi/2).
    // Choose the nearest pi-equivalent angle to avoid an unnecessary half turn.
    const double pi = std::acos(-1.0);
    const double short_axis = std::remainder(place_object_yaw_, pi) + 0.5 * pi;
    active_grasp_angle_ += std::remainder(short_axis - active_grasp_angle_, pi);
    ROS_INFO("Placing %s with object long-axis yaw %.3f rad in %s",
             category.c_str(), place_object_yaw_, target_frame_.c_str());
  }
  publishProgress("PREPLACE", category);
  if (!xyInTargetFrame(place_frame_, place->second, place_x, place_y) ||      // 将目标放置位置转换到目标坐标系下
      !moveToPreplace(place_x, place_y, preplace_z, category))  // 移动到目标放置位置上方
    return false;
  setQueueVisionPhase(QueueVisionPhase::MASKED);
  publishProgress("PLACE", category);
  if (!cartesianTo(makePose(place_x, place_y, place_z), category + " place"))
    return false;
  publishProgress("RELEASE", category);
  if (!commandGripper(gripper_open_) || !releasePayload() || !setGraspAttachment(object_model_name, false) ||
      !wallSleep(0.5, stop_requested_))
    return false;
  publishProgress("RETREAT", category);
  completed = cartesianTo(makePose(place_x, place_y, preplace_z), category + " retreat");
  if (completed)
  {
    completion_counts_.completed(category);
    publishCompletedCounts();
    publishProgress("PICK_DONE", category);
  }
  return completed; // 移动到目标放置位置上方
}

void SortingTask::publishCompletedCounts()
{
  const auto counts = completion_counts_.snapshot();
  std::uint64_t total = 0;
  std::ostringstream stream;
  stream << "{\"schema_version\":1,\"scope\":\"node_session\",\"session\":\""
         << detail::jsonEscape(completion_session_) << "\",\"counts\":{";
  bool first = true;
  for (const auto& item : counts)
  {
    if (!first) stream << ',';
    first = false;
    stream << '"' << detail::jsonEscape(item.first) << "\":" << item.second;
    total += item.second;
  }
  stream << "},\"total\":" << total << '}';
  std_msgs::String message;
  message.data = stream.str();
  completed_counts_publisher_.publish(message);
}

bool SortingTask::sortingOperation()
{
  if (continuous_sorting_)
    return continuousSortingOperation();
  bool all_complete = !sort_classes_.empty();// 分拣类别列表不为空
  for (const auto& category : sort_classes_)
    all_complete = all_complete && completed_categories_.count(category) != 0;// 检查所有类别是否已经完成
  if (all_complete)
  {
    completed_categories_.clear();// 若都完成分拣了，清空已完成类别列表
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      for (auto& item : target_tracks_)
        item.second.picked = false;// 重置所有目标为未拾取
    }
    publishTargetCache();
  }
  for (std::size_t index = 0; index < sort_classes_.size(); ++index)
  {
    const std::string& category = sort_classes_[index];
    if (stop_requested_.load())
      return false;
    if (completed_categories_.count(category))
    {
      ROS_INFO("Skipping completed category '%s' in workspace '%s'", category.c_str(), workspace_id_.c_str());
      continue;
    }
    publishState(State::DETECTING, category);
    aubo_perception::DetectedObject detected;// 检测到的目标对象消息：颜色、面积、位置
    if (!waitForObject(category, ros::WallTime::now(), detected))// 获取目标对象消息
      return false;
    observation_ready_.store(false);
    publishState(State::PICKING, category);
    if (!pickAndPlace(detected))
      return false;
    completed_categories_.insert(category);// 标记该类别物体已完成抓取
    markTargetPicked(category);
    if (index + 1 < sort_classes_.size())
    {
      publishState(State::OBSERVING, "next object");
      if (!observation())// 移动到观察位姿 并确认检测到的目标
        return false;
    }
  }
  observation_ready_.store(false);
  if (!finish_named_target_.empty())
  {
    publishState(State::HOMING, finish_named_target_);
    return moveNamed(finish_named_target_);
  }
  return true;
}

}  // namespace aubo_sorting_core
