#ifndef __PATH_FOLLOW__
#define __PATH_FOLLOW__

#include <cstdint>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include "common/input_timing.hpp"
#include "common/msg/navigation_fallback.hpp"
#include "common/msg/speed_limited_path.hpp"
#include "common/msg/speed_profiled_path.hpp"
#include "common/msg/curve_profiled_path.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

struct VehicleState
{
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
  float yaw{0.0f};
  float linear{0.0f};
  float angular{0.0f};
};

struct PathNode
{
  float x{0.0f};
  float y{0.0f};
  float s{0.0f};
  double yaw{0.0}, kappa{0.0};
};

struct ControllerParams
{
  std::vector<double> Q_Set{2.0, 2.0, 3.0};
  std::vector<double> R_Set{7.0, 4.0};
  double desired_speed{1.0};
  double max_acceleration{0.4};
  double max_deceleration{0.6};
  double max_angular_acceleration{1.0};
  double riccati_tolerance{0.005};
  double riccati_max_iterations{2000};
  double alignment_threshold{0.6};
  double alignment_gain{1.5};
  double curvature_alpha{0.8};
  double Angular_max{1.0};
  double angular_deadband_radps{0.0};
  double skid_steer_angular_gain{1.0};
  double Linear_max{1.5};
  double Linear_min{0.0};
  double turn_linear_limit{0.5};
  double d_stop{1.0};
  double w_threshold_sharp_turn{0.9};
  double w_threshold_gentle_turn{0.55};
  double odom_timeout_sec{0.5};
  double path_timeout_sec{1.0};
  double tf_timeout_sec{1.0};
  double localization_timeout_sec{1.0};
};

class PathFollow
{
public:
  explicit PathFollow(const rclcpp::Node::SharedPtr & node);
  void GetParams();
  void RefreshParameters();

  bool CallbackFlag();
  bool ComputeLqrCommand();
  void SteeringLinearAttenuation();
  void Stop();
  void PubCmd(bool mustDoStop = false);
  void BeginCycle();
  void CallbacksFinished() {input_timing_->callbacks_finished();}
  void PublishInputTiming() {input_timing_->publish();}
  void PublishTrackingMetrics();

  double RATE{20.0};

private:
  friend struct CurveControlTest;
  static std::string normalize_frame_id(std::string frame_id);

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<navigation_diagnostics::InputTiming> input_timing_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tracking_metrics_pub_;

  enum class Limit {
    LinearMax, StoppingDistance, Curvature, HeadingAlignment, NonnegativeLinear,
    AngularMax, AngularAcceleration, SteeringAttenuation, LinearAcceleration,
    LinearDeceleration, SteeringHardCap, ProtectionStop, GoalReached, Waiting, InsGapSpeedCap,
    CurveSpeedPreview, ObstacleApproach, TerrainPreview, ReplanHold, Count
  };
  struct TrackingSample {
    double lateral_error = std::numeric_limits<double>::quiet_NaN();
    double heading_error = std::numeric_limits<double>::quiet_NaN();
    double curvature = std::numeric_limits<double>::quiet_NaN();
    double filtered_curvature = std::numeric_limits<double>::quiet_NaN();
    double preview_speed_limit = std::numeric_limits<double>::quiet_NaN();
    double reference_speed = std::numeric_limits<double>::quiet_NaN();
    double goal_distance = std::numeric_limits<double>::quiet_NaN();
    std::uint32_t limit_mask = 0;
  } tracking_sample_;
  void MarkLimit(Limit reason);
  double RecordLimit(Limit reason, double before, double after);
  double SteeringGain(double angular_speed) const;
  double PreviewCurveSpeedLimit(std::size_t segment, double station) const;
  const char * ControlStateName() const;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr obstacle_speed_limit_sub_;
  double obstacle_speed_release_map_age_sec_{0.25};
  std::chrono::steady_clock::time_point obstacle_speed_received_{};
  double obstacle_speed_limit_mps_{std::numeric_limits<double>::max()};
  double obstacle_speed_target_mps_{std::numeric_limits<double>::max()};
  double obstacle_speed_release_candidate_mps_{std::numeric_limits<double>::max()};
  unsigned obstacle_speed_clear_frames_{0};
  rclcpp::Time obstacle_speed_limit_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time obstacle_speed_updated_at_{0, 0, RCL_ROS_TIME};
  void AcceptObstacleSpeedLimit(const geometry_msgs::msg::TwistStamped & msg);
  void UpdateObstacleSpeedLimit();
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr replan_speed_limit_sub_;
  geometry_msgs::msg::TwistStamped replan_speed_limit_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
  std::string global_path_topic_;
  rclcpp::Time last_global_path_goal_{0, 0, RCL_ROS_TIME};
  rclcpp::Time replan_steering_until_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr OdomSub;
  std::string OdomSubTopic;
  void OdomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg);

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr PathSub;
  rclcpp::Subscription<common::msg::SpeedLimitedPath>::SharedPtr terrain_trajectory_sub_;
  rclcpp::Subscription<common::msg::SpeedProfiledPath>::SharedPtr terrain_profiled_trajectory_sub_;
  using CurvePath = common::msg::CurveProfiledPath;
  rclcpp::Subscription<CurvePath>::SharedPtr curve_trajectory_sub_;
  bool enable_curve_command_limits_{false};
  struct CurveLimits {
    bool active{};
    double speed{}, acceleration{}, yaw_rate{}, yaw_acceleration{};
  } curve_;
  void AcceptTerrainTrajectory(const nav_msgs::msg::Path & path,
    const builtin_interfaces::msg::Time & map_stamp, double target_speed,
    const common::msg::SpeedProfiledPath * profile = nullptr, const CurvePath * curve = nullptr);
  bool enable_terrain_trajectory_{false};
  bool enable_terrain_speed_profile_{false};
  bool enable_navigation_recovery_{false};
  double TerrainSpeedCeiling() const;
  double LinearRampUpper() const;
  double InterpolateTerrainProfileSpeed(double station) const;
  std::vector<float> terrain_profile_s_, terrain_profile_speeds_;
  double terrain_target_speed_mps_{0.0};
  double active_terrain_target_speed_mps_{0.0};
  double terrain_map_timeout_sec_{0.5};
  double terrain_decel_limit_mps2_{1.2};
  builtin_interfaces::msg::Time terrain_map_stamp_;
  std::string PathSubTopic;
  void PathCallback(const nav_msgs::msg::Path & msg);

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr DesPointSub;
  std::string DesPointSubTopic;
  void DesPointCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msgPtr);


  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr CmdPub;
  std::string CmdPubTopic;
  geometry_msgs::msg::Twist cmd;
  // Actuator request history is separate from LQR reference history and survives parameter resets.
  double last_published_linear_{0.0};
  double last_published_angular_{0.0};
  double previous_curvature_{0.0};
  double steering_linear_ceiling_{0.0};

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr BrakePub;
  std::string BrakePubTopic;
  std_msgs::msg::Bool brake;

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;

  bool odom_flag{false};
  bool path_flag{false};
  bool stop_flag{true};
  bool desPose_flag{false};
  bool isMapPath_flag{true};
  enum class ControlState {Waiting, Tracking, Blocked, Reached};
  ControlState control_state_{ControlState::Waiting};
  std::string stop_reason_{"waiting for a stamped goal"};
  void SetStopState(ControlState state, const std::string & reason);
  void ResetControl();
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr StatusPub;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr LocalizationSub;
  bool require_localization_pose_{true}, localization_flag_{false};
  bool enable_curve_speed_preview_{false};
  float measured_linear_{0};
  builtin_interfaces::msg::Time goal_stamp_, odom_stamp_, tf_stamp_, localization_stamp_;
  std::chrono::steady_clock::time_point odom_received_, path_received_, localization_received_;

  using NavigationFallback = common::msg::NavigationFallback;
  bool enable_start_alignment_{false}, start_alignment_cycle_{false};
  double alignment_max_drift_m_{0.10};
  double alignment_max_odom_speed_mps_{0.05};
  double alignment_max_map_age_sec_{0.35}, alignment_max_ndt_age_sec_{0.35};
  bool alignment_wheel_feedback_{false}, alignment_wheel_valid_{false};
  builtin_interfaces::msg::Time alignment_wheel_stamp_;
  std::chrono::steady_clock::time_point alignment_wheel_received_;
  double alignment_wheel_speed_{0};
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr alignment_wheel_sub_;
  bool heading_alignment_cycle_{false};
  bool alignment_global_route_valid_{false};
  bool StartAlignmentInputsFresh() const;
  bool enable_ins_gap_fallback_{false}, using_ins_gap_fallback_{false};
  double ins_gap_speed_limit_;
  rclcpp::Subscription<NavigationFallback>::SharedPtr fallback_sub_;
  NavigationFallback planner_mode_;
  std::chrono::steady_clock::time_point planner_mode_received_;
  bool SelectPlannerNavigationMode(bool odom_fresh);
  bool FallbackPermissionFresh() const;

  std::vector<PathNode> path_ref;
  std::vector<PathNode> path_ref_candidate_;
  std::uint64_t trajectory_revision_{0};
  std::int64_t trajectory_goal_stamp_ns_{0};
  std::int64_t trajectory_event_stamp_ns_{0};
  const char * trajectory_event_{"none"};
  geometry_msgs::msg::PoseStamped des_pose_msg;

  VehicleState state_now, nominal_state_;

  ControllerParams UsingParams;
  ControllerParams ReadControllerParams() const;
  static void ValidateControllerParams(const ControllerParams & params);
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;


  int aim_num{-1};

};

#endif  // __PATH_FOLLOW__
