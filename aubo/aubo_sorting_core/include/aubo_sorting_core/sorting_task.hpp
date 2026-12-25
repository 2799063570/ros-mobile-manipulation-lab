#ifndef AUBO_SORTING_CORE_SORTING_TASK_HPP
#define AUBO_SORTING_CORE_SORTING_TASK_HPP

#include <actionlib/client/simple_action_client.h>
#include <aubo_perception/DetectedObject.h>
#include <aubo_perception/DetectedObjectArray.h>
#include <control_msgs/FollowJointTrajectoryAction.h>
#include <dynamic_reconfigure/server.h>
#include <aubo_sorting_core/SortingTaskConfig.h>
#include <geometry_msgs/PoseStamped.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/ExecuteTrajectoryAction.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/PlanningScene.h>
#include <moveit_msgs/DisplayTrajectory.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/JointState.h>
#include <aubo_sorting_core/timeout_preview.hpp>
#include <std_msgs/String.h>
#include <std_srvs/Empty.h>
#include <std_srvs/Trigger.h>
#include <tf/transform_listener.h>
#include <aubo_sorting_core/instance_queue.hpp>
#include <aubo_sorting_core/reachability.hpp>
#include <aubo_sorting_core/completion_counts.hpp>

#include <atomic>
#include <cstdint>
#include <condition_variable>
#include <functional>
#include <iosfwd>
#include <map>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace aubo_sorting_core
{

class SortingTask
{
public:
  SortingTask(ros::NodeHandle nh, ros::NodeHandle private_nh);
  ~SortingTask();

  SortingTask(const SortingTask&) = delete;
  SortingTask& operator=(const SortingTask&) = delete;

  void start();

private:
  enum class State {
    DETECTING,
    ERROR,
    HOMING,
    IDLE,
    INITIALIZING,
    OBSERVING,
    OPENING,
    PICKING,
    PREPARING,
    READY,
    SORTING,
    STOPPED };
  // Detection messages keep arriving throughout arm motion.  Only frames from
  // geometrically useful parts of the trajectory may update the instance queue.
  enum class QueueVisionPhase { DISABLED, COLLECT, APPROACH, MASKED };
  static const char* stateName(State state);

  using GripperClient = actionlib::SimpleActionClient<control_msgs::FollowJointTrajectoryAction>;

  struct TargetTrack     // 目标跟踪结构体
  {
    double x{0.0};
    double y{0.0};
    int count{0};// 被检测到的次数
    double m2{0.0};
    ros::WallTime last_seen;
    bool picked{false};
  };

  struct WorkspaceConfig
  {
    std::string id;
    std::vector<double> table_center;
    std::vector<double> table_size;
    std::string table_frame;
    double table_z{0.0};
    std::string place_frame;
    std::map<std::string, std::vector<double>> place_targets;
    std::map<std::string, std::string> grasp_model_names;
  };

  struct EmptyObservation
  {
    int frames{0};
    double elapsed_s{0.0};
    double valid_frame_age_s{0.0};
    bool observing{false};
    bool has_valid_frame{false};
    bool confirmed{false};
    const char* last_reset_reason{"initial"};
  };

  void loadParameters();
  void publishProgress(const std::string& phase, const std::string& description);
  void setQueueVisionPhase(QueueVisionPhase phase);
  bool reservedTargetOccluded(const aubo_perception::DetectedObjectArray& message);
  bool waitForInstanceTransforms(const aubo_perception::DetectedObjectArray& message,std::string& error);
  bool runExperimentStage(const std::string& stage, const std::string& description,
                          const std::function<bool()>& operation);
  void experimentEvent(const std::string& kind, const std::string& stage,
                       const std::string& description, const std::string& status,
                       double elapsed = 0.0, std::uint64_t span = 0, std::uint64_t parent = 0,
                       const std::function<void(std::ostream&)>& append_fields = {},
                       std::uint64_t event_instance = 0);
  bool pickAndPlaceImpl(const aubo_perception::DetectedObject& detected);
  bool planAndExecuteImpl(const std::string& description, double wrist1_limit,
                          const geometry_msgs::PoseStamped* transfer_goal);
  bool setSeededIkTarget(const geometry_msgs::PoseStamped& pose, const moveit_msgs::Constraints& constraints,
                         double timeout);
  bool cartesianToImpl(const geometry_msgs::PoseStamped& pose, const std::string& description, bool complete, bool released);
  bool commandGripperImpl(double position, const std::string& category);
  bool commandInspireGripper(double position, const std::string& category);
  bool checkInspireGrip(const std::string& stage, int motion, int opening);
  bool verifyInspireGrip(const std::string& stage);
  bool verifyPickSite(const aubo_perception::DetectedObject& detected);
  bool refreshOctomapImpl();
  bool waitForObjectImpl(const std::string& category, const ros::WallTime& not_before,
                        aubo_perception::DetectedObject& detected);
  bool externalPlan(const moveit_msgs::MotionPlanRequest& request,
                    moveit::planning_interface::MoveGroupInterface::Plan& plan);
  bool revalidatePlan(moveit::planning_interface::MoveGroupInterface::Plan& plan,
                      const moveit_msgs::MotionPlanRequest& request,
                      moveit::planning_interface::MoveGroupInterface::Plan* alternative = nullptr,
                      std::string* rejected_path = nullptr);
  void recordPlan(const moveit::planning_interface::MoveGroupInterface::Plan& plan);
  void recordAudit(const moveit_msgs::PlanningScene& scene, const moveit_msgs::RobotState& start,
                   const moveit_msgs::RobotTrajectory& trajectory,
                   const moveit_msgs::MotionPlanRequest& request, bool valid,
                   const std::string& reason, unsigned int samples);
  void setupDynamicReconfigure();
  void reconfigureCallback(SortingTaskConfig& config, uint32_t level);
  bool verifyLoadedUpperArmLimit() const;
  void initialize();
  void publishState(State state, const std::string& detail = std::string());
  void setFailure(const std::string& category, const std::string& detail);

  void detectionCallback(const aubo_perception::DetectedObjectArrayConstPtr& message);
  void graspStatusCallback(const std_msgs::StringConstPtr& message);
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& message);
  void planningSceneCallback(const moveit_msgs::PlanningSceneConstPtr& message);
  void workspaceUpdateCallback(const std_msgs::StringConstPtr& message);

  bool observeService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response);
  bool startService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response);
  bool stopService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response);
  bool openService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response);
  bool prepareWorkService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response);
  bool homeService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response);
  bool configureWorkspaceService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response);

  std::pair<bool, std::string> startOperation(State state,
                                              const std::function<bool()>& operation);
  bool observationOperation();
  bool initialObservationOperation();
  bool openOperation();
  bool homeOperation();
  bool prepareWorkOperation();
  bool sortingOperation();
  bool continuousSortingOperation();
  void targetWorker();
  void resetInstanceQueue();
  void resetInstanceQueueLocked();
  bool switchDetectionModel(const std::string& model, double confidence);
  bool canChangePayloadCollision(bool enable);
  // The caller holds queue_mutex_ while resetting or reading the observation window.
  void resetEmptyObservation(const char* reason);
  EmptyObservation emptyObservation(const ros::WallTime& now) const;
  void writeEmptyObservation(std::ostream& out, const EmptyObservation& observation) const;
  void processInstanceFrame(const aubo_perception::DetectedObjectArray& message);
  void publishInstanceQueue();
  void publishCompletedCounts();
  bool validateReservedTarget();
  bool observation();
  bool verifyVisibleCategories();
  bool pickAndPlace(const aubo_perception::DetectedObject& detected);

  geometry_msgs::PoseStamped makePose(double x, double y, double z) const;
  bool xyInTargetFrame(const std::string& source_frame, const std::vector<double>& xy,
                       double& x, double& y);
  bool moveToPreplace(double x, double y, double z, const std::string& category);
  bool moveToPose(const geometry_msgs::PoseStamped& pose, const std::string& description,
                  bool constrain_pregrasp_wrist1 = false, bool preplace = false);
  bool moveNamed(const std::string& target);
  bool planAndExecute(const std::string& description, double wrist1_limit = 0.0,
                      const geometry_msgs::PoseStamped* transfer_goal = nullptr);
  bool usesNativeNsg() const;
  bool executeNsg(const moveit_msgs::RobotTrajectory& trajectory);
  bool cartesianTo(const geometry_msgs::PoseStamped& target_pose,
                   const std::string& description, bool require_complete = false, bool released = false);
  bool liftWithRecovery(double x, double y, const std::string& description);
  bool commandGripper(double position, const std::string& category = {});
  bool addTableCollision();
  bool refreshOctomap();

  bool waitForGraspPlugin();
  bool setGraspAttachment(const std::string& model_name, bool attach);
  bool checkPayloadClear();
  bool attachForLift(const moveit_msgs::CollisionObject& box,
                     moveit_msgs::AttachedCollisionObject& restore_after_lift);
  bool applyPayload(const moveit_msgs::AttachedCollisionObject& payload);
  bool releasePayload();
  bool readPayloadScene(moveit_msgs::PlanningScene& scene);
  void releaseAttachedObjectNoWait();

  void updateTargetCache(const aubo_perception::DetectedObjectArray& message);
  bool detectionInCacheFrame(const aubo_perception::DetectedObjectArray& message,
                             const aubo_perception::DetectedObject& detected,
                             double& x, double& y);
  void publishTargetCache();
  static const std::string& objectCategory(const aubo_perception::DetectedObject& detected);
  void markTargetPicked(const std::string& category);
  bool cachedObject(const std::string& category, aubo_perception::DetectedObject& detected);
  bool waitForObject(const std::string& category, const ros::WallTime& not_before,
                     aubo_perception::DetectedObject& detected);

  bool workspaceFromParam(const XmlRpc::XmlRpcValue& value, WorkspaceConfig& workspace,
                          std::string& error) const;
  bool workspaceFromJson(const std::string& json, WorkspaceConfig& workspace,
                         std::string& error) const;
  bool applyWorkspace(const WorkspaceConfig& workspace, std::string& error);

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  tf::TransformListener tf_listener_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> arm_;
  moveit::planning_interface::PlanningSceneInterface scene_;
  std::unique_ptr<GripperClient> gripper_client_;

  ros::Publisher experiment_publisher_, experiment_trajectory_publisher_, experiment_audit_publisher_;
  bool experiment_enabled_{false}, revalidate_trajectories_{false};
  bool optimize_transfers_{false};
  int pregrasp_audit_retries_{0};
  int transfer_audit_retries_{0};
  double trajectory_audit_step_{0.02};
  std::string experiment_run_id_, experiment_condition_, experiment_scene_id_;
  std::string planning_pipeline_, planner_id_, planning_service_;
  std::string detection_model_;
  double sorting_confidence_{0.60};
  bool online_detection_{false}, payload_configured_{false};
  ros::Time detection_model_epoch_;
  std::atomic<std::uint64_t> experiment_sequence_{0};
  ros::Publisher state_publisher_;
  ros::Publisher progress_publisher_;
  ros::Publisher detection_summary_publisher_;
  ros::Publisher base_lock_publisher_;
  ros::Publisher failure_publisher_;
  ros::Publisher target_cache_publisher_;
  ros::Publisher completed_counts_publisher_;
  ros::Publisher grasp_attach_publisher_;
  ros::Publisher grasp_detach_publisher_;
  void setupTimeoutPreview();
  void timeoutState(const sensor_msgs::JointStateConstPtr& sample);
  void previewFromStop(const sensor_msgs::JointState& sample, TimeoutGoal goal);
  void rememberGoal(const std::string& description, const moveit_msgs::MotionPlanRequest& request,
                    const geometry_msgs::PoseStamped* retreat = nullptr);
  TimeoutPreview preview_;
  ros::Time timeout_stamp_;
  bool timeout_replan_{false};
  std::atomic<bool> feedback_fault_{false}, preview_cancelled_{false};
  ros::Publisher preview_done_, preview_path_;
  ros::Subscriber timeout_state_sub_;
  moveit::core::RobotModelConstPtr preview_model_;
  ros::Subscriber detection_subscriber_;
  ros::Subscriber grasp_status_subscriber_;
  ros::Subscriber cloud_subscriber_;
  ros::Subscriber planning_scene_subscriber_;
  ros::Subscriber workspace_subscriber_;
  ros::ServiceClient clear_octomap_client_;
  std::unique_ptr<actionlib::SimpleActionClient<moveit_msgs::ExecuteTrajectoryAction>> nsg_execution_client_;
  ros::ServiceClient inspire_open_client_, inspire_close_client_, inspire_stop_client_, inspire_state_client_;
  ros::ServiceClient inspire_open_limit_client_, inspire_current_open_client_;
  std::string gripper_backend_;
  int inspire_speed_{500}, inspire_force_{100};
  std::map<std::string,int> inspire_force_by_class_;
  int inspire_open_tolerance_{5};
  int inspire_min_closure_{50}, inspire_max_drift_{30};
  int inspire_initial_opening_{-1};
  double inspire_minimum_{0}, inspire_maximum_{0};
  bool inspire_hold_{false}, inspire_load_pending_{false}, inspire_verify_vision_{false};
  double inspire_vision_timeout_{1.5}, inspire_match_xy_{0.025}, inspire_match_z_{0.010};
  double fingertip_offset_{0}, minimum_grasp_overlap_{0};
  double inspire_motion_timeout_{5.0};
  std::vector<ros::ServiceServer> services_;
  std::unique_ptr<dynamic_reconfigure::Server<SortingTaskConfig>> reconfigure_server_;

  std::string group_name_;
  std::string end_effector_link_;
  std::string target_frame_;
  std::string detections_topic_;
  std::string gripper_action_name_;
  std::string table_frame_;
  std::string observation_named_target_;
  std::string work_ready_named_target_;
  std::string grasp_attach_topic_;
  std::string grasp_detach_topic_;
  std::string grasp_status_topic_;
  std::string place_frame_;
  std::string finish_named_target_;
  std::string point_cloud_topic_;
  std::string planning_scene_topic_;
  std::string clear_octomap_service_;
  std::string base_lock_topic_;
  std::string target_cache_frame_;
  std::string failure_topic_;
  std::string workspace_config_param_;
  std::string workspace_update_topic_;
  std::string planning_frame_;

  std::vector<double> table_center_;// 桌面中心点坐标
  std::vector<double> table_size_;// 桌面尺寸
  std::vector<double> grasp_rpy_;
  std::vector<double> observation_pose_;
  std::vector<std::string> sort_classes_;
  std::map<std::string, std::string> grasp_model_names_;
  std::map<std::string, std::vector<double>> place_targets_;

  // 感知抓取参数仅在一次抓放期间生效，观察位姿仍使用原始 grasp_rpy。
  std::string height_mode_{"table"};
  bool allow_stacked_objects_{false};
  bool use_detected_angle_{false}, use_detected_width_{false};
  std::vector<std::string> symmetric_place_classes_;
  bool use_place_object_yaw_{false};
  double place_object_yaw_{0.0}; // Object long-axis yaw in target_frame; gripper is pi-symmetric.
  double active_grasp_angle_{0.0}, height_tolerance_{0.02};
  double gripper_width_open_{-1.0}, gripper_width_closed_{-1.0}, width_close_scale_{0.9};
  double table_z_{0.14};
  double table_collision_margin_{0.0};
  double object_height_{0.04};
  double grasp_height_offset_{0.01};
  std::string grasp_height_reference_{"center"};
  double grasp_surface_inset_{0.01};
  double stacked_grasp_offset_z_{0.0}, stacked_support_min_height_{0.02};
  double minimum_gripper_height_{0.06};
  double pregrasp_height_{0.25};
  double lift_height_{0.30};
  double lift_min_height_{0.30};
  double lift_height_step_{0.02};
  int lift_max_attempts_{5};
  double preplace_height_{0.30};  // Height above the table for placement approach/retreat.
  double place_clearance_{0.02};
  double minimum_place_z_{-std::numeric_limits<double>::infinity()};
  double cartesian_step_{0.01};
  double minimum_cartesian_fraction_{0.90};
  double gripper_open_{0.0};
  double gripper_closed_{0.28};
  double gripper_motion_time_{0.8};
  double gripper_contact_tolerance_{0.30};
  double grasp_attachment_timeout_{3.0};
  double detection_timeout_{15.0};
  double detection_settle_time_{1.0};
  double observation_verification_timeout_{4.0};
  double grasp_offset_x_{0.0};
  double grasp_offset_y_{0.0};
  double velocity_scaling_{0.15};
  double acceleration_scaling_{0.15};
  double gripper_server_timeout_{30.0};
  double scene_update_timeout_{10.0};
  double octomap_wait_timeout_{30.0};
  double target_cache_max_age_{30.0};
  double target_cache_outlier_distance_{0.12};
  double target_cache_fallback_delay_{2.0};
  double planning_time_{12.0};
  double pregrasp_wrist1_limit_{0.0};
  int detection_samples_{8};
  int observation_verification_min_frames_{1};
  int target_cache_min_observations_{5};
  bool use_grasp_attachment_{true};
  bool use_payload_collision_{false};
  double payload_xy_padding_{0.0};
  std::vector<std::string> payload_touch_links_;
  // Only the serialized operation worker writes these. Keep the recovery
  // interlock if closing, scene synchronization or release was interrupted.
  bool payload_pending_{false};
  moveit_msgs::AttachedCollisionObject payload_;
  bool verify_observation_detections_{false};
  bool auto_move_to_observation_{true};
  bool auto_start_{false};
  bool require_octomap_{false};
  bool target_cache_fallback_enabled_{true};

  mutable std::mutex data_mutex_;
  mutable std::mutex operation_mutex_;
  aubo_perception::DetectedObjectArrayConstPtr detections_;
  ros::WallTime detections_wall_time_;
  std::string grasp_status_;// attached:|detached: + model_name(碰撞体名称)
  std::uint64_t grasp_status_sequence_{0};
  std::string attached_model_;
  ros::WallTime last_cloud_wall_time_;
  std::size_t cloud_points_{0};
  std::uint64_t octomap_sequence_{0};// Octomap更新计数器
  std::string last_failure_;
  std::string workspace_id_{"default"};
  WorkspaceConfig pending_workspace_;
  bool has_pending_workspace_{false};
  std::set<std::string> completed_categories_;
  CompletionCounts completion_counts_;
  std::string completion_session_;
  std::map<std::string, TargetTrack> target_tracks_;
  State state_{State::INITIALIZING};
  std::atomic<bool> busy_{true};
  std::atomic<bool> initialized_{false};
  std::atomic<bool> observation_ready_{false};
  std::atomic<bool> stop_requested_{false};
  bool robot_limits_valid_{false};
  std::thread initialization_thread_;
  std::thread operation_thread_;
  using ObjectQueue = InstanceQueue<aubo_perception::DetectedObject>;
  ObjectQueue instance_queue_;
  VerticalReach vertical_reach_;
  void checkQueueReachability();  // caller holds queue_mutex_
  ros::WallTime unreachable_since_;
  int unreachable_frames_{0};
  bool unreachable_remaining_{false};  // motion worker only
  bool continuous_sorting_{true};
  double queue_frame_max_age_{1.0}, queue_empty_confirmation_{2.0}, queue_reserved_max_age_{30.0};
  double queue_place_exclusion_radius_{0.08}, queue_gripper_exclusion_radius_{0.10};
  double queue_height_tolerance_{0.04};
  double queue_occlusion_radius_{0.06};
  double queue_tf_wait_timeout_{0.15};
  std::vector<std::string> queue_occlusion_links_;
  bool queue_target_occluded_{false}; // Protected by queue_mutex_.
  ros::WallTime queue_occlusion_checked_at_;
  int queue_occlusion_clear_frames_{3}, queue_occlusion_clear_observations_{0};
  double queue_reserved_recheck_timeout_{2.0};
  int queue_empty_min_frames_{5};
  std::mutex queue_mutex_;
  std::condition_variable queue_condition_;
  aubo_perception::DetectedObjectArrayConstPtr pending_detection_;
  std::thread target_thread_;
  std::atomic<bool> target_worker_shutdown_{false};
  ros::Time queue_epoch_, queue_last_stamp_;
  ros::WallTime queue_last_frame_, queue_last_source_frame_, queue_empty_since_;
  int queue_empty_frames_{0};
  const char* queue_empty_last_reset_reason_{"initial"};
  std::atomic<std::uint64_t> active_instance_id_{0}; // Written by the execution thread.
  std::atomic<bool> grasp_secured_{false}; // 夹紧前保留目标的视觉观测，夹紧后才屏蔽夹爪邻域。
  std::atomic<QueueVisionPhase> queue_vision_phase_{QueueVisionPhase::DISABLED};
};

}  // namespace aubo_sorting_core

#endif  // AUBO_SORTING_CORE_SORTING_TASK_HPP
