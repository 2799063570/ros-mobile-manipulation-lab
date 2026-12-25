#include <aubo_sorting_core/sorting_task.hpp>
#include <aubo_sorting_core/ExperimentAudit.h>
#include <aubo_perception/SetDetectionModel.h>
#include <aubo_perception/ConfigureDetection.h>
#include <aubo_sorting_core/payload_collision.hpp>

// Generic category-sorting task; the executable and ROS node retain their historical names.
#include "task_utils.hpp"
#include <inspire_gripper/move_max.h>
#include <inspire_gripper/move_min.h>
#include <inspire_gripper/move_minhold.h>
#include <inspire_gripper/set_es.h>
#include <inspire_gripper/get_grip_state.h>
#include <inspire_gripper/get_openlimit.h>
#include <inspire_gripper/get_copen.h>
#include <std_msgs/Bool.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <thread>

namespace aubo_sorting_core
{
using detail::wallSleep;

const std::string& SortingTask::objectCategory(const aubo_perception::DetectedObject& detected)
{
  return detected.class_name.empty() ? detected.color : detected.class_name;
}

SortingTask::SortingTask(ros::NodeHandle nh, ros::NodeHandle private_nh)
  : nh_(std::move(nh)), private_nh_(std::move(private_nh)), tf_listener_(ros::Duration(30.0))
{
  loadParameters();
  completion_counts_.configure(sort_classes_);
  completion_session_ = std::to_string(ros::WallTime::now().toNSec());
  robot_limits_valid_ = verifyLoadedUpperArmLimit();// 检证机械臂基座数第二个关节 

  arm_.reset(new moveit::planning_interface::MoveGroupInterface(group_name_));// 初始化MoveGroupInterface
  arm_->setEndEffectorLink(end_effector_link_);
  arm_->setPoseReferenceFrame(target_frame_);
  if (use_payload_collision_) {
    const auto model = arm_->getRobotModel();
    if (!model->hasLinkModel(target_frame_) || !model->hasLinkModel(end_effector_link_))
      throw std::runtime_error("payload collision needs robot links for target frame and TCP");
    for (const auto& link : payload_touch_links_)
      if (!model->hasLinkModel(link)) throw std::runtime_error("unknown payload touch link: " + link);
  }
  if (continuous_sorting_) {
    vertical_reach_ = VerticalReach::fromModel(*arm_->getRobotModel()->getURDF(),
        target_frame_, end_effector_link_, grasp_rpy_[0], grasp_rpy_[1],
        arm_->getGoalPositionTolerance(), arm_->getGoalOrientationTolerance());
    if (!vertical_reach_.enabled())
      ROS_WARN("Vertical reach precheck unavailable for this model/frame/tool; retaining normal planning");
    else
      ROS_INFO("Vertical reach precheck enabled (arm %.3f m, tool %.3f m)", vertical_reach_.arm, vertical_reach_.tool);
  }
  arm_->setPlanningTime(planning_time_);
  arm_->setPlanningPipelineId(planning_pipeline_);
  if (!planner_id_.empty()) arm_->setPlannerId(planner_id_);
  arm_->setNumPlanningAttempts(10);
  arm_->setMaxVelocityScalingFactor(velocity_scaling_);
  arm_->setMaxAccelerationScalingFactor(acceleration_scaling_);
  planning_frame_ = arm_->getPlanningFrame();
  if (gripper_backend_ == "trajectory")
    gripper_client_.reset(new GripperClient(gripper_action_name_, true));
  else
  {
    inspire_open_client_ = nh_.serviceClient<inspire_gripper::move_max>("/inspire_gripper/move_max");
    inspire_close_client_ = inspire_hold_ ?
        nh_.serviceClient<inspire_gripper::move_minhold>("/inspire_gripper/move_minhold") :
        nh_.serviceClient<inspire_gripper::move_min>("/inspire_gripper/move_min");
    inspire_state_client_ = nh_.serviceClient<inspire_gripper::get_grip_state>("/inspire_gripper/get_grip_state");
    inspire_stop_client_ = nh_.serviceClient<inspire_gripper::set_es>("/inspire_gripper/set_es");
    inspire_open_limit_client_ = nh_.serviceClient<inspire_gripper::get_openlimit>("/inspire_gripper/get_openlimit");
    inspire_current_open_client_ = nh_.serviceClient<inspire_gripper::get_copen>("/inspire_gripper/get_copen");
  }

  if (experiment_enabled_) {
    experiment_publisher_ = nh_.advertise<std_msgs::String>("/sorting/experiment_events", 200);
    experiment_trajectory_publisher_ = nh_.advertise<moveit_msgs::DisplayTrajectory>("/sorting/experiment_trajectory", 20);
    experiment_audit_publisher_ = nh_.advertise<aubo_sorting_core::ExperimentAudit>("/sorting/experiment_audit", 5);
  }
  state_publisher_ = nh_.advertise<std_msgs::String>("/sorting/state", 1, true);// 状态机
  progress_publisher_ = nh_.advertise<std_msgs::String>("/sorting/progress", 1, true);
  detection_summary_publisher_ = nh_.advertise<std_msgs::String>("/sorting/detection_summary", 1, true);// 检测结果汇总 例如：红1,绿0,蓝1
  base_lock_publisher_ = nh_.advertise<std_msgs::Bool>(base_lock_topic_, 1, true);// 机械臂是否在执行任务 移动底盘是否需要被锁住
  failure_publisher_ = nh_.advertise<std_msgs::String>(failure_topic_, 1, true);// 任务失败原因
  target_cache_publisher_ = nh_.advertise<std_msgs::String>("/sorting/target_cache", 1, true);// 目标的信息目标颜色、平均位置、观测次数、置信度、离散程度、目标年龄以及是否已抓取
  completed_counts_publisher_ = nh_.advertise<std_msgs::String>("/sorting/completed_counts", 1, true);
  publishCompletedCounts();
  grasp_attach_publisher_ = nh_.advertise<std_msgs::String>(grasp_attach_topic_, 1);// 将目标吸附到夹爪上
  grasp_detach_publisher_ = nh_.advertise<std_msgs::String>(grasp_detach_topic_, 1);// 从夹爪上分离目标

  detection_subscriber_ = nh_.subscribe(detections_topic_, 1, &SortingTask::detectionCallback, this);
  grasp_status_subscriber_ = nh_.subscribe(grasp_status_topic_, 5,
                                           &SortingTask::graspStatusCallback, this);// 抓取状态的反馈
  workspace_subscriber_ = nh_.subscribe(workspace_update_topic_, 1,
                                        &SortingTask::workspaceUpdateCallback, this);// 动态接收新的工作区配置 例如换工作台、换桌子位置、换放置区域、换物体模型名称
  if (require_octomap_)
  {
    cloud_subscriber_ = nh_.subscribe(point_cloud_topic_, 1, &SortingTask::cloudCallback, this);// 订阅点云话题
    planning_scene_subscriber_ = nh_.subscribe(planning_scene_topic_, 5,
                                               &SortingTask::planningSceneCallback, this);// 订阅规划场景话题
    clear_octomap_client_ = nh_.serviceClient<std_srvs::Empty>(clear_octomap_service_);// 初始化清除Octomap服务客户端
  }

  services_.push_back(nh_.advertiseService("/sorting/move_to_observation",
                                            &SortingTask::observeService, this));// 请求机械臂移动到观测位置
  services_.push_back(nh_.advertiseService("/sorting/start", &SortingTask::startService, this));// 开始执行分拣任务请求
  services_.push_back(nh_.advertiseService("/sorting/stop", &SortingTask::stopService, this));// 停止执行分拣任务请求
  services_.push_back(nh_.advertiseService("/sorting/open_gripper", &SortingTask::openService, this));// 打开夹爪请求
  services_.push_back(nh_.advertiseService("/sorting/prepare_work",
                                            &SortingTask::prepareWorkService, this));//让机械臂移动跑动模式
  services_.push_back(nh_.advertiseService("/sorting/home", &SortingTask::homeService, this));// 请求机械臂移动到home
  services_.push_back(nh_.advertiseService("/sorting/configure_workspace",
                                            &SortingTask::configureWorkspaceService, this));// 配置工作区请求

  setupDynamicReconfigure();
  setupTimeoutPreview();

  std_msgs::Bool unlocked;
  unlocked.data = false;
  base_lock_publisher_.publish(unlocked);
  std_msgs::String empty_failure;
  failure_publisher_.publish(empty_failure);
  publishTargetCache();// 发布目前检测到的结果
  publishState(State::INITIALIZING, "waiting for controllers and gripper");
}

SortingTask::~SortingTask()
{
  preview_cancelled_.store(true);
  timeout_state_sub_.shutdown();
  reconfigure_server_.reset();
  detection_subscriber_.shutdown();
  target_worker_shutdown_.store(true);
  queue_condition_.notify_all();
  stop_requested_.store(true);
  if (arm_)
    arm_->stop();
  if (gripper_client_)
    gripper_client_->cancelAllGoals();
  if (initialization_thread_.joinable())
    initialization_thread_.join();
  if (operation_thread_.joinable())
    operation_thread_.join();
  if (target_thread_.joinable())
    target_thread_.join();
}

void SortingTask::start()
{
  if (continuous_sorting_)
    target_thread_ = std::thread(&SortingTask::targetWorker, this);
  initialization_thread_ = std::thread(&SortingTask::initialize, this);
}

const char* SortingTask::stateName(State state)
{
  switch (state)
  {
    case State::DETECTING: return "DETECTING";
    case State::ERROR: return "ERROR";
    case State::HOMING: return "HOMING";
    case State::IDLE: return "IDLE";
    case State::INITIALIZING: return "INITIALIZING";
    case State::OBSERVING: return "OBSERVING";
    case State::OPENING: return "OPENING";
    case State::PICKING: return "PICKING";
    case State::PREPARING: return "PREPARING";
    case State::READY: return "READY";
    case State::SORTING: return "SORTING";
    case State::STOPPED: return "STOPPED";
  }
  return "ERROR";
}

void SortingTask::publishState(State state, const std::string& detail)
{
  // 负责更新状态机的状态为state并通过话题发布
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    state_ = state;
  }
  std_msgs::String message;
  message.data = stateName(state);
  if (!detail.empty())
    message.data += " | " + detail;
  state_publisher_.publish(message);
  publishProgress(stateName(state), detail);
  ROS_INFO_STREAM("Sorting state: " << message.data);
}

void SortingTask::publishProgress(const std::string& phase, const std::string& description)
{
  std_msgs::String message;
  std::ostringstream out;
  out.precision(17);
  out << "{\"phase\":\"" << detail::jsonEscape(phase)
      << "\",\"description\":\"" << detail::jsonEscape(description)
      << "\",\"wall_stamp\":" << ros::WallTime::now().toSec() << '}';
  message.data = out.str();
  progress_publisher_.publish(message);
  experimentEvent("progress", phase, description, "entered");
}

void SortingTask::setFailure(const std::string& category, const std::string& detail)
{
  std_msgs::String message;
  message.data = category + " | " + detail;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_failure_ = message.data;// 保存最近的失败信息  失败类型|失败详情
  }
  failure_publisher_.publish(message);
  experimentEvent("failure", category, detail, "failure");
  ROS_ERROR_STREAM("Sorting failure: " << message.data);
}

void SortingTask::initialize()
{
  // Resolve configured names against the actually loaded SRDF, before accepting work.
  const auto names = arm_->getNamedTargets();
  for (const auto& target : {work_ready_named_target_, observation_named_target_, finish_named_target_})
  {
    if (!target.empty() && std::find(names.begin(), names.end(), target) == names.end())
    {
      busy_.store(false);
      setFailure("CONFIGURATION_FAILED", "SRDF group '" + group_name_ + "' has no named target '" + target + "'");
      publishState(State::ERROR, "configured named target missing from loaded SRDF");
      return;
    }
  }
  if (!robot_limits_valid_) // 检证机械臂基座数第二个关节 是否在范围[-60, 60]内
  {
    busy_.store(false);
    publishState(State::ERROR, "loaded upperArm_joint limit is not +/-60 deg");
    return;
  }
  if (!waitForGraspPlugin()) // 等待抓取吸附插件加载完成
  {
    busy_.store(false);
    publishState(State::ERROR, "Gazebo grasp plugin unavailable");
    return;
  }
  publishState(State::INITIALIZING, "waiting for gripper action");
  if (gripper_client_ ? !gripper_client_->waitForServer(ros::Duration(gripper_server_timeout_)) :
      !(inspire_open_client_.waitForExistence(ros::Duration(gripper_server_timeout_)) &&
        inspire_close_client_.waitForExistence(ros::Duration(gripper_server_timeout_)) &&
        inspire_stop_client_.waitForExistence(ros::Duration(gripper_server_timeout_)) &&
        inspire_state_client_.waitForExistence(ros::Duration(gripper_server_timeout_)) &&
        inspire_open_limit_client_.waitForExistence(ros::Duration(gripper_server_timeout_)) &&
        inspire_current_open_client_.waitForExistence(ros::Duration(gripper_server_timeout_))))// 等待夹爪动作服务器启动
  {
    busy_.store(false);
    publishState(State::ERROR, gripper_client_ ? "gripper action server unavailable" :
        "Inspire services unavailable, check gripper driver and /inspire_gripper/get_grip_state");
    return;
  }
  if (!addTableCollision()) // 添加桌子到规划场景中
  {
    busy_.store(false);
    publishState(State::ERROR, "sorting table missing from planning scene");
    return;
  }
  if (!refreshOctomap()) // 刷新octomap
  {
    busy_.store(false);
    publishState(State::ERROR, "RGB-D cloud or MoveIt OctoMap unavailable");
    return;
  }
  initialized_.store(true);// 完成初始化
  busy_.store(false);
  publishState(State::IDLE, "controllers ready");
  if (auto_move_to_observation_)
    startOperation(State::OBSERVING, std::bind(&SortingTask::initialObservationOperation, this));
  else if (auto_start_)
    startOperation(State::SORTING, std::bind(&SortingTask::sortingOperation, this));
}

std::pair<bool, std::string> SortingTask::startOperation(
    State state, const std::function<bool()>& operation)
{
  // 启动一个操作 在非busy_下 
  {
    std::lock_guard<std::mutex> lock(operation_mutex_);
    if (feedback_fault_.load())
      return std::make_pair(false, "joint feedback timeout, restart required");
    if (busy_.load())
      return std::make_pair(false, "another operation is running");
    if (!initialized_.load())
      return std::make_pair(false, "sorting node is not initialized");
    busy_.store(true);
    preview_.clear();
    stop_requested_.store(false);// 清除停止请求标志
    {
      std::lock_guard<std::mutex> data_lock(data_mutex_);
      last_failure_.clear();// 清除故障信息
    }
    std_msgs::String empty;
    failure_publisher_.publish(empty);// 发布空字符串 清除故障信息
    std_msgs::Bool locked;
    locked.data = true;
    base_lock_publisher_.publish(locked);// 发布锁定信号 通知底盘锁定
  }
  // 如果操作线程已经存在并且可连接，则等待其完成
  if (operation_thread_.joinable())
    operation_thread_.join();
  // 启动一个新的线程来执行操作 捕获状态+操作函数
  operation_thread_ = std::thread([this, state, operation]() {
    bool success = false;
    unreachable_remaining_ = false;
    publishState(state);
    try
    {
      success = (state == State::OPENING || checkPayloadClear()) &&
                runExperimentStage("operation", stateName(state), operation);
    }
    catch (const std::exception& exception)
    {
      ROS_ERROR_STREAM("Sorting operation failed: " << exception.what());
      publishState(State::ERROR, exception.what());
    }
    {
      std::lock_guard<std::mutex> lock(operation_mutex_);
      busy_.store(false);// 操作完成，清除busy_标志
    }
    std_msgs::Bool unlocked;
    unlocked.data = false;
    base_lock_publisher_.publish(unlocked);// 发布解锁信号 通知底盘解锁
    if (feedback_fault_.load())
    {
      observation_ready_.store(false);
      publishState(State::ERROR, "joint feedback timeout, restart required");
    }
    else if (stop_requested_.load())
    {
      observation_ready_.store(false);
      publishState(State::STOPPED, "operation cancelled");
    }
    else if (success)
      publishState(State::READY, unreachable_remaining_ ? "仅剩不可达目标，已跳过，请重新摆放并前往观察位" :
                                                         "waiting for panel command");
    else
      publishState(State::ERROR, "operation failed");
  });
  return std::make_pair(true, "command accepted");
}

bool SortingTask::observeService(std_srvs::Trigger::Request&,
                                      std_srvs::Trigger::Response& response)
{
  const auto result = startOperation(State::OBSERVING,
      std::bind(&SortingTask::observationOperation, this));
  response.success = result.first;
  response.message = result.second;
  return true;
}

bool SortingTask::startService(std_srvs::Trigger::Request&,
                                    std_srvs::Trigger::Response& response)
{
  if (!observation_ready_.load())
  {
    response.success = false;
    response.message = "move to observation pose and confirm detections first";
    return true;
  }
  const auto result = startOperation(State::SORTING, std::bind(&SortingTask::sortingOperation, this));
  response.success = result.first;
  response.message = result.second;
  return true;
}

bool SortingTask::stopService(std_srvs::Trigger::Request&,
                                   std_srvs::Trigger::Response& response)
{
  const auto request_started = std::chrono::steady_clock::now();
  const auto request_ros_stamp = ros::Time::now();
  const auto request_wall_stamp = ros::WallTime::now();
  const auto request_instance_id = active_instance_id_.load();
  std::lock_guard<std::mutex> lock(operation_mutex_);
  stop_requested_.store(true);
  if (feedback_fault_.load()) preview_cancelled_.store(true);
  preview_.clear();
  response.success = true;
  if (gripper_client_)
    gripper_client_->cancelAllGoals();
  else
  {
    inspire_gripper::set_es stop;
    response.success = inspire_stop_client_.call(stop) && stop.response.setes_accepted;
  }
  arm_->stop();
  response.message = response.success ? "stop requested" : "Inspire stop was not acknowledged";
  if (response.success && !busy_.load() && initialized_.load())
  {
    // Idle stop must also provide fresh acknowledgement for mission recovery.
    std_msgs::Bool unlocked;
    unlocked.data = false;
    base_lock_publisher_.publish(unlocked);
    publishState(State::STOPPED, "idle stop confirmed");
  }
  if (experiment_enabled_) {
    const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - request_started);
    experimentEvent("stop_reply", "STOP", response.message,
                    response.success ? "accepted" : "gripper_unacknowledged", elapsed.count(), 0, 0,
                    [&](std::ostream& out) {
                      out << ",\"request_ros_stamp\":" << request_ros_stamp.toSec()
                          << ",\"request_wall_stamp\":" << request_wall_stamp.toSec()
                          << ",\"request_instance_id\":" << request_instance_id;
                    });
  }
  return true;
}

bool SortingTask::openService(std_srvs::Trigger::Request&,
                                   std_srvs::Trigger::Response& response)
{
  const auto result = startOperation(State::OPENING, std::bind(&SortingTask::openOperation, this));
  response.success = result.first;
  response.message = result.second;
  return true;
}

bool SortingTask::prepareWorkService(std_srvs::Trigger::Request&,
                                          std_srvs::Trigger::Response& response)
{
  const auto result = startOperation(State::PREPARING,
      std::bind(&SortingTask::prepareWorkOperation, this));
  response.success = result.first;
  response.message = result.second;
  return true;
}

bool SortingTask::homeService(std_srvs::Trigger::Request&,
                                   std_srvs::Trigger::Response& response)
{
  const auto result = startOperation(State::HOMING, std::bind(&SortingTask::homeOperation, this));
  response.success = result.first;
  response.message = result.second;
  return true;
}

bool SortingTask::observationOperation()
{
  if (continuous_sorting_)
    resetInstanceQueue();// 清空目标队列
  queue_vision_phase_.store(continuous_sorting_ ? QueueVisionPhase::COLLECT :
                                                QueueVisionPhase::DISABLED);
  if (!observation())
  {
    queue_vision_phase_.store(QueueVisionPhase::DISABLED);
    return false;
  }
  if (!continuous_sorting_ && verify_observation_detections_ && !verifyVisibleCategories()) // Legacy per-class verification.
  {
    observation_ready_.store(false);
    return false;
  }
  return true;
}

bool SortingTask::initialObservationOperation()
{
  if (!observationOperation())
    return false;
  return !auto_start_ || sortingOperation();
}

bool SortingTask::openOperation()
{
  if (!commandGripper(gripper_open_) || !releasePayload())
    return false;
  std::string model;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    model = attached_model_;
  }
  return model.empty() || setGraspAttachment(model, false);
}

bool SortingTask::homeOperation()
{
  observation_ready_.store(false);
  queue_vision_phase_.store(QueueVisionPhase::DISABLED);
  return moveNamed(finish_named_target_);
}

void SortingTask::setupDynamicReconfigure()
{
  // Seed the server with the YAML values already loaded by loadParameters().
  private_nh_.setParam("planning_pipeline", planning_pipeline_);
  private_nh_.setParam("planner_id", planner_id_);
  private_nh_.setParam("detection_model", detection_model_);
  private_nh_.setParam("inspire_min_closure", inspire_min_closure_);
  private_nh_.setParam("use_payload_collision", use_payload_collision_);
  private_nh_.setParam("sorting_confidence", sorting_confidence_);
  private_nh_.setParam("detection_timeout", detection_timeout_);
  private_nh_.setParam("detection_samples", detection_samples_);
  private_nh_.setParam("grasp_offset_x", grasp_offset_x_);
  private_nh_.setParam("grasp_offset_y", grasp_offset_y_);
  private_nh_.setParam("stacked_grasp_offset_z", stacked_grasp_offset_z_);
  private_nh_.setParam("stacked_support_min_height", stacked_support_min_height_);
  private_nh_.setParam("velocity_scaling", velocity_scaling_);
  private_nh_.setParam("acceleration_scaling", acceleration_scaling_);
  private_nh_.setParam("target_cache_min_observations", target_cache_min_observations_);
  private_nh_.setParam("queue_max_age", instance_queue_.max_age);
  private_nh_.setParam("queue_merge_distance", instance_queue_.merge_distance);
  private_nh_.setParam("queue_merge_overlap", instance_queue_.merge_overlap);
  private_nh_.setParam("minimum_gripper_height", minimum_gripper_height_);
  reconfigure_server_.reset(new dynamic_reconfigure::Server<SortingTaskConfig>(private_nh_));
  dynamic_reconfigure::Server<SortingTaskConfig>::CallbackType callback =
      [this](SortingTaskConfig& config, uint32_t level) { reconfigureCallback(config, level); };
  reconfigure_server_->setCallback(callback);
}

bool SortingTask::canChangePayloadCollision(bool enable)
{
  if (gripper_backend_!="inspire" || !payload_configured_ || !initialized_.load()) return false;
  const auto model = arm_->getRobotModel();
  if (enable && (!model->hasLinkModel(target_frame_) || !model->hasLinkModel(end_effector_link_))) return false;
  for (const auto& link : payload_touch_links_)
    if (enable && !model->hasLinkModel(link)) return false;
  // Never hide a retained load, including a stale attachment from another session.
  moveit_msgs::PlanningScene scene;
  return readPayloadScene(scene) && !payload::find(scene) && !payload::inWorld(scene);
}

bool SortingTask::switchDetectionModel(const std::string& model, double confidence)
{
  if (model!=detection_model_ && (detection_model_.empty() || (model!="gc_yolo" && model!="yolo11n")))
    return false;
  if (online_detection_) {
    auto client = nh_.serviceClient<aubo_perception::ConfigureDetection>("/grasp_geometry/configure_detection");
    aubo_perception::ConfigureDetection update;
    update.request.model = model;
    update.request.confidence = confidence;
    if (!client.call(update) || !update.response.success) {
      ROS_WARN_STREAM("Detector settings rejected: " << update.response.message);
      return false;
    }
  } else {
    if (confidence!=sorting_confidence_) return false;
    auto client = nh_.serviceClient<aubo_perception::SetDetectionModel>("/ultralytics_yolo/select_model");
    aubo_perception::SetDetectionModel selection;
    selection.request.model = model;
    if (!client.call(selection) || !selection.response.success) {
      ROS_WARN_STREAM("Detector switch failed: " << selection.response.message);
      return false;
    }
  }
  sorting_confidence_ = confidence;
  detection_model_ = model;
  resetInstanceQueueLocked();
  std::lock_guard<std::mutex> lock(data_mutex_);
  detection_model_epoch_ = ros::Time::now();
  detections_.reset();
  detections_wall_time_ = ros::WallTime();
  return true;
}

void SortingTask::reconfigureCallback(SortingTaskConfig& config, uint32_t)
{
  // startOperation() uses this mutex when claiming the only motion worker.
  std::lock_guard<std::mutex> lock(operation_mutex_);
  std::lock_guard<std::mutex> queue_lock(queue_mutex_);
  const bool planner_changed = config.planning_pipeline != planning_pipeline_ || config.planner_id != planner_id_;
  const bool detector_changed = config.detection_model != detection_model_ ||
      config.sorting_confidence != sorting_confidence_;
  const bool closure_changed = config.inspire_min_closure != inspire_min_closure_;
  const bool payload_changed = config.use_payload_collision != use_payload_collision_;
  bool planner_valid = true;
  if (planner_changed && !busy_.load())
  {
    // Query the running plugins; unknown IDs can otherwise silently fall back.
    std::vector<moveit_msgs::PlannerInterfaceDescription> interfaces;
    planner_valid = planning_service_.empty() && arm_->getInterfaceDescriptions(interfaces);
    if (planner_valid)
    {
      std::string pipeline = config.planning_pipeline.empty() ?
          arm_->getDefaultPlanningPipelineId() : config.planning_pipeline;
      if (pipeline.empty() && interfaces.size() == 1)
        pipeline = interfaces.front().pipeline_id;
      planner_valid = false;
      for (const auto& interface : interfaces)
      {
        if (interface.pipeline_id != pipeline) continue;
        planner_valid = config.planner_id.empty();
        for (const auto& id : interface.planner_ids)
          planner_valid = planner_valid ||
              (id == config.planner_id && (id.find('[') == std::string::npos ||
                                          id.compare(0, group_name_.size() + 1, group_name_ + "[") == 0)) ||
              id == group_name_ + "[" + config.planner_id + "]";
        break;
      }
    }
  }
  const bool unchanged = config.detection_timeout == detection_timeout_ &&
      config.detection_samples == detection_samples_ &&
      config.grasp_offset_x == grasp_offset_x_ &&
      config.grasp_offset_y == grasp_offset_y_ &&
      config.stacked_grasp_offset_z == stacked_grasp_offset_z_ &&
      config.stacked_support_min_height == stacked_support_min_height_ &&
      config.velocity_scaling == velocity_scaling_ &&
      config.acceleration_scaling == acceleration_scaling_ &&
      config.target_cache_min_observations == target_cache_min_observations_ &&
      config.queue_max_age == instance_queue_.max_age &&
      config.queue_merge_distance==instance_queue_.merge_distance && config.queue_merge_overlap==instance_queue_.merge_overlap &&
      config.minimum_gripper_height==minimum_gripper_height_ && !planner_changed && !detector_changed &&
      !closure_changed && !payload_changed;
  const bool finite = std::isfinite(config.detection_timeout) && std::isfinite(config.grasp_offset_x) &&
      std::isfinite(config.grasp_offset_y) && std::isfinite(config.velocity_scaling) &&
      std::isfinite(config.acceleration_scaling) && std::isfinite(config.queue_max_age) &&
      std::isfinite(config.queue_merge_distance) && std::isfinite(config.queue_merge_overlap) &&
      std::isfinite(config.minimum_gripper_height);
  const bool stacked_valid=std::isfinite(config.stacked_grasp_offset_z) &&
      config.stacked_grasp_offset_z>=-.05 && config.stacked_grasp_offset_z<=.05 &&
      std::isfinite(config.stacked_support_min_height) && config.stacked_support_min_height>=.005 &&
      config.stacked_support_min_height<=.30;
  if (busy_.load() || feedback_fault_.load() || !std::isfinite(config.sorting_confidence) ||
      config.sorting_confidence<0 || config.sorting_confidence>1 ||
      ((closure_changed || payload_changed || detector_changed) &&
       (payload_pending_ || inspire_load_pending_ || grasp_secured_.load())) ||
      (closure_changed && (gripper_backend_!="inspire" ||
       config.inspire_min_closure<=inspire_open_tolerance_ || config.inspire_min_closure>=1000-inspire_open_tolerance_)) ||
      !planner_valid || !finite || !stacked_valid || config.detection_timeout <= queue_empty_confirmation_ ||
      config.queue_max_age > instance_queue_.retention || config.queue_max_age > queue_reserved_max_age_ ||
      config.queue_merge_distance>instance_queue_.match_distance || config.queue_merge_distance<=0 ||
      config.queue_merge_overlap<=0 || config.queue_merge_overlap>1 || config.minimum_gripper_height<0 ||
      config.minimum_gripper_height>=std::min({pregrasp_height_,lift_min_height_,preplace_height_}) ||
      (payload_changed && !canChangePayloadCollision(config.use_payload_collision)) ||
      (detector_changed && !switchDetectionModel(config.detection_model, config.sorting_confidence)))
  {
    config.planning_pipeline = planning_pipeline_;
    config.planner_id = planner_id_;
    config.detection_model = detection_model_;
    config.sorting_confidence = sorting_confidence_;
    config.inspire_min_closure = inspire_min_closure_;
    config.use_payload_collision = use_payload_collision_;
    config.detection_timeout = detection_timeout_;
    config.detection_samples = detection_samples_;
    config.grasp_offset_x = grasp_offset_x_;
    config.grasp_offset_y = grasp_offset_y_;
    config.stacked_grasp_offset_z = stacked_grasp_offset_z_;
    config.stacked_support_min_height = stacked_support_min_height_;
    config.velocity_scaling = velocity_scaling_;
    config.acceleration_scaling = acceleration_scaling_;
    config.target_cache_min_observations = target_cache_min_observations_;
    config.queue_max_age = instance_queue_.max_age;
    config.queue_merge_distance=instance_queue_.merge_distance;
    config.queue_merge_overlap=instance_queue_.merge_overlap;
    config.minimum_gripper_height=minimum_gripper_height_;
    if (!unchanged)
      ROS_WARN_THROTTLE(2.0, "Sorting parameters rejected: task busy, algorithm unavailable, or invalid task parameters");
    return;
  }
  if (payload_changed && !config.use_payload_collision)
    ROS_WARN("MoveIt carried-object collision geometry disabled for subsequent picks");
  use_payload_collision_ = config.use_payload_collision;
  inspire_min_closure_ = config.inspire_min_closure;
  detection_timeout_ = config.detection_timeout;
  detection_samples_ = config.detection_samples;
  if (grasp_offset_x_ != config.grasp_offset_x || grasp_offset_y_ != config.grasp_offset_y) {
    instance_queue_.invalidate();
    resetEmptyObservation("grasp_offset_changed");
  }
  grasp_offset_x_ = config.grasp_offset_x;
  grasp_offset_y_ = config.grasp_offset_y;
  stacked_grasp_offset_z_ = config.stacked_grasp_offset_z;
  stacked_support_min_height_ = config.stacked_support_min_height;
  velocity_scaling_ = config.velocity_scaling;
  acceleration_scaling_ = config.acceleration_scaling;
  minimum_gripper_height_=config.minimum_gripper_height;
  if (planner_changed)
  {
    planning_pipeline_ = config.planning_pipeline;
    planner_id_ = config.planner_id;
    // Changing the pipeline clears MoveGroupInterface's planner ID.
    arm_->setPlanningPipelineId(planning_pipeline_);
    arm_->setPlannerId(planner_id_);
  }
  if (target_cache_min_observations_ != config.target_cache_min_observations ||
      instance_queue_.max_age != config.queue_max_age || instance_queue_.merge_distance!=config.queue_merge_distance ||
      instance_queue_.merge_overlap!=config.queue_merge_overlap)
    instance_queue_.invalidate();
  target_cache_min_observations_ = config.target_cache_min_observations;
  instance_queue_.min_observations = target_cache_min_observations_;
  instance_queue_.max_age = config.queue_max_age;
  instance_queue_.merge_distance=config.queue_merge_distance;
  instance_queue_.merge_overlap=config.queue_merge_overlap;
  arm_->setMaxVelocityScalingFactor(velocity_scaling_);
  arm_->setMaxAccelerationScalingFactor(acceleration_scaling_);
}

bool SortingTask::prepareWorkOperation()
{
  observation_ready_.store(false);
  queue_vision_phase_.store(QueueVisionPhase::DISABLED);
  return refreshOctomap() && addTableCollision() && moveNamed(work_ready_named_target_);
}

bool SortingTask::observation()
{
  observation_ready_.store(false);
  if (!refreshOctomap() || !addTableCollision())  // 需要先更新octomap和场景碰撞模型
    return false;
  const bool success = observation_named_target_.empty() ?
      moveToPose(makePose(observation_pose_[0], observation_pose_[1], observation_pose_[2]),
                 "camera observation pose") :
      moveNamed(observation_named_target_);
  if (!success || !wallSleep(detection_settle_time_, stop_requested_))
    return false;
  observation_ready_.store(true);
  return true;
}

}  // namespace aubo_sorting_core
