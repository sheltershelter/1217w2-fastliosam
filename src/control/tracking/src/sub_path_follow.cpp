#include "common/parameter_policy.hpp"
#include "tracking/path_follow.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

PathFollow::PathFollow(const rclcpp::Node::SharedPtr & node)
: node_(node), buffer_(node_->get_clock()), listener_(buffer_, node_)
{
  GetParams();
  if (enable_start_alignment_ && alignment_wheel_feedback_) {
    alignment_wheel_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/chassis/measured_twist", rclcpp::QoS(1), [this](const geometry_msgs::msg::TwistStamped & m) {
        alignment_wheel_valid_ = m.header.frame_id == "base_link" && m.header.stamp.sec >= 0 &&
          m.header.stamp.nanosec < 1000000000 && std::isfinite(m.twist.linear.x) &&
          std::isfinite(m.twist.angular.z) && std::abs(m.twist.angular.z) <= 3.0;
        if (!alignment_wheel_valid_) return;
        alignment_wheel_speed_ = std::abs(m.twist.linear.x);
        alignment_wheel_stamp_ = m.header.stamp;
        alignment_wheel_received_ = std::chrono::steady_clock::now();
      });
  }
  input_timing_ = std::make_unique<navigation_diagnostics::InputTiming>(
    node_, "/tracking/input_timing");
  if (enable_ins_gap_fallback_) {
    fallback_sub_ = node_->create_subscription<NavigationFallback>(
      "/local_planning/navigation_fallback", rclcpp::QoS(1), [this](const NavigationFallback & msg) {
        planner_mode_ = msg;
        planner_mode_received_ = std::chrono::steady_clock::now();
      });
  }
  const auto localization_topic = node_->get_parameter("LocalizationSubTopic").as_string();
  LocalizationSub = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    localization_topic, rclcpp::QoS(1), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
      localization_flag_ = normalize_frame_id(msg->header.frame_id) == "map" &&
        std::isfinite(msg->pose.position.x + msg->pose.position.y);
      if (localization_flag_) {
        localization_stamp_ = msg->header.stamp;
        localization_received_ = std::chrono::steady_clock::now();
      }
    });
  StatusPub = node_->create_publisher<std_msgs::msg::String>(
    "/tracking/state", rclcpp::QoS(1).transient_local().reliable());
  tracking_metrics_pub_ = node_->create_publisher<std_msgs::msg::String>(
    "/tracking/metrics", rclcpp::QoS(5).best_effort());
  obstacle_speed_limit_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/local_planning/obstacle_speed_limit", rclcpp::QoS(1),
    [this](const geometry_msgs::msg::TwistStamped & msg) { AcceptObstacleSpeedLimit(msg); });
  if (enable_navigation_recovery_) {
    const auto global_route_qos = rclcpp::QoS(1).transient_local().reliable();
    replan_speed_limit_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/global_planning/replan_speed_limit", global_route_qos,
      [this](const geometry_msgs::msg::TwistStamped & msg) {
        const auto & stamp = msg.header.stamp;
        if (msg.header.frame_id == "map" && stamp.sec >= 0 && stamp.nanosec < 1000000000 &&
            std::isfinite(msg.twist.linear.x) && msg.twist.linear.x > 0.0 &&
            rclcpp::Time(stamp) >= rclcpp::Time(replan_speed_limit_.header.stamp))
          replan_speed_limit_ = msg;
      });
    global_path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
      global_path_topic_, global_route_qos, [this](const nav_msgs::msg::Path & msg) {
        const auto & stamp = msg.header.stamp;
        if (msg.header.frame_id != "map" || stamp.sec < 0 ||
            stamp.nanosec >= 1000000000 || (!stamp.sec && !stamp.nanosec)) return;
        const auto goal = rclcpp::Time(stamp);
        if (goal < last_global_path_goal_) return;
        if (msg.poses.size() < 3) {
          if (stamp == goal_stamp_ || goal == last_global_path_goal_) alignment_global_route_valid_ = false;
          return;
        }
        alignment_global_route_valid_ = true;
        if (goal == last_global_path_goal_ && stamp == goal_stamp_)
          replan_steering_until_ = node_->now() + rclcpp::Duration::from_seconds(1.0);
        last_global_path_goal_ = goal;
      });
  }

  OdomSub = node_->create_subscription<nav_msgs::msg::Odometry>(
    OdomSubTopic, rclcpp::QoS(1),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      OdomCallback(msg);
    });
  if (enable_curve_command_limits_) {
    curve_trajectory_sub_ = node_->create_subscription<CurvePath>(
      "/local_planning/curve_profiled_path", rclcpp::QoS(1), [this](const CurvePath & curve) {
        const auto & msg = curve.trajectory;
        AcceptTerrainTrajectory(msg.path, msg.map_stamp, msg.target_speed_mps, &msg, &curve);
      });
  } else if (enable_terrain_speed_profile_) {
    terrain_profiled_trajectory_sub_ = node_->create_subscription<common::msg::SpeedProfiledPath>(
      "/local_planning/speed_profiled_path", rclcpp::QoS(1),
      [this](const common::msg::SpeedProfiledPath & msg) {
        AcceptTerrainTrajectory(msg.path, msg.map_stamp, msg.target_speed_mps, &msg);
      });
  } else if (enable_terrain_trajectory_) {
    terrain_trajectory_sub_ = node_->create_subscription<common::msg::SpeedLimitedPath>(
      "/local_planning/speed_limited_path", rclcpp::QoS(1),
      [this](const common::msg::SpeedLimitedPath & msg) {
        AcceptTerrainTrajectory(msg.path, msg.map_stamp, msg.target_speed_mps);
      });
  } else {
    PathSub = node_->create_subscription<nav_msgs::msg::Path>(
      PathSubTopic, rclcpp::QoS(1),
      [this](const nav_msgs::msg::Path & msg) { PathCallback(msg); });
  }
  DesPointSub = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    DesPointSubTopic, rclcpp::QoS(10),
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
      DesPointCallback(msg);
    });

  CmdPub = node_->create_publisher<geometry_msgs::msg::Twist>(CmdPubTopic, rclcpp::QoS(10));
  BrakePub = node_->create_publisher<std_msgs::msg::Bool>(BrakePubTopic, rclcpp::QoS(10));


  stop_flag = true;
  path_flag = false;
  odom_flag = false;
  desPose_flag = false;
  brake.data = false;
}

void PathFollow::AcceptTerrainTrajectory(const nav_msgs::msg::Path & path,
  const builtin_interfaces::msg::Time & map_stamp, double target_speed,
  const common::msg::SpeedProfiledPath * profile, const CurvePath * curve)
{
  if (path.header.stamp != goal_stamp_) return;
  if (path.poses.empty()) {
    curve_ = {};
    terrain_profile_s_.clear();
    terrain_profile_speeds_.clear();
    if (enable_terrain_speed_profile_) active_terrain_target_speed_mps_ = 0.0;
    PathCallback(path);
    return;
  }
  if (map_stamp.sec < 0 || map_stamp.nanosec >= 1000000000 ||
      (!map_stamp.sec && !map_stamp.nanosec) || !std::isfinite(target_speed) || target_speed <= 0.0) {
    path_flag = false;
    SetStopState(ControlState::Blocked, "invalid terrain trajectory speed or map timestamp");
    return;
  }
  const double age = (node_->now() - rclcpp::Time(map_stamp)).seconds();
  if (age < -0.1 || age > terrain_map_timeout_sec_ ||
      rclcpp::Time(map_stamp) < rclcpp::Time(terrain_map_stamp_)) return;
  const bool has_samples = profile && (!profile->profile_s.empty() || !profile->profile_speeds_mps.empty() ||
                                      !profile->profile_curvatures.empty());
  CurveLimits caps{};
  if (curve && curve->slow_curve) {
    caps = {true, curve->speed_cap_mps, curve->acceleration_cap_mps2,
            curve->yaw_rate_cap_radps, curve->yaw_acceleration_cap_radps2};
    if (!has_samples || !(caps.speed > 0 && caps.speed <= 0.30 && target_speed <= caps.speed + 1e-6 &&
        caps.acceleration > 0 && std::isfinite(caps.acceleration) &&
        caps.yaw_rate > 0 && caps.yaw_rate <= 0.30 + 1e-6 &&
        caps.yaw_acceleration > 0 && caps.yaw_acceleration <= 0.30)) {
      path_flag = false;
      SetStopState(ControlState::Blocked, "invalid slow curve command limits");
      return;
    }
  } else if (curve && (curve->speed_cap_mps != 0 || curve->acceleration_cap_mps2 != 0 ||
                       curve->yaw_rate_cap_radps != 0 || curve->yaw_acceleration_cap_radps2 != 0)) {
    path_flag = false;
    SetStopState(ControlState::Blocked, "unexpected limits on normal path");
    return;
  }
  if (has_samples) {
    const auto & s = profile->profile_s;
    const auto & speeds = profile->profile_speeds_mps;
    const auto & curvature = profile->profile_curvatures;
    bool valid = s.size() >= 2 && s.size() == path.poses.size() && s.size() == speeds.size() &&
      s.size() == curvature.size() && s.front() == 0.0f && s.back() > 0.0f;
    for (std::size_t i = 0; valid && i < s.size(); ++i) {
      valid = std::isfinite(s[i]) && (i == 0 || s[i] >= s[i - 1]) && std::isfinite(speeds[i]) &&
        speeds[i] > 0.0f && std::isfinite(curvature[i]);
      if (caps.active)
        valid = valid && speeds[i] <= caps.speed + 1e-6 &&
          caps.speed * std::abs(curvature[i]) <= caps.yaw_rate + 1e-5 &&
          caps.acceleration * std::abs(curvature[i]) <= 0.5 * caps.yaw_acceleration + 1e-5;
    }
    if (!valid) {
      path_flag = false;
      SetStopState(ControlState::Blocked, "invalid terrain speed profile");
      return;
    }
  }
  PathCallback(path);
  if (!path_flag) return;
  if (has_samples) {
    if (std::abs(path_ref.back().s - profile->profile_s.back()) > 0.05f) {
      path_flag = false;
      SetStopState(ControlState::Blocked, "terrain speed profile station mismatch");
      return;
    }
    terrain_profile_s_ = profile->profile_s;
    terrain_profile_speeds_ = profile->profile_speeds_mps;
  } else {
    terrain_profile_s_.clear();
    terrain_profile_speeds_.clear();
  }
  curve_ = caps;
  terrain_map_stamp_ = map_stamp;
  terrain_target_speed_mps_ = target_speed;
  active_terrain_target_speed_mps_ = target_speed;
}

void PathFollow::AcceptObstacleSpeedLimit(const geometry_msgs::msg::TwistStamped & msg)
{
  const auto & stamp = msg.header.stamp;
  const double limit = msg.twist.linear.x;
  if (msg.header.frame_id != "veh" || stamp.sec < 0 || stamp.nanosec >= 1000000000 ||
      (!stamp.sec && !stamp.nanosec) || !std::isfinite(limit) || limit <= 0.0) return;
  const auto now = node_->now();
  const rclcpp::Time map_time(stamp);
  const double age = (now - map_time).seconds();
  if (age < -0.1 || age > 0.50) return;

  if (map_time < obstacle_speed_limit_stamp_ &&
      (obstacle_speed_limit_stamp_ - now).seconds() <= 0.1) return;
  if (!enable_navigation_recovery_) {
    obstacle_speed_limit_stamp_ = map_time;
    obstacle_speed_limit_mps_ = limit;
    return;
  }
  const double gap = (map_time - obstacle_speed_limit_stamp_).seconds();
  if (gap == 0.0 && limit >= obstacle_speed_target_mps_) return;
  if (gap > 0.25 || gap < 0.0) {
    obstacle_speed_clear_frames_ = 0;
    obstacle_speed_target_mps_ = obstacle_speed_limit_mps_;
  }
  obstacle_speed_limit_stamp_ = map_time;
  obstacle_speed_received_ = std::chrono::steady_clock::now();
  if (limit <= obstacle_speed_target_mps_) {
    obstacle_speed_target_mps_ = limit;
    obstacle_speed_limit_mps_ = std::min(obstacle_speed_limit_mps_, limit);
    obstacle_speed_clear_frames_ = 0;
  } else if (gap != 0.0) {
    obstacle_speed_release_candidate_mps_ = obstacle_speed_clear_frames_ == 0 ? limit :
      std::min(obstacle_speed_release_candidate_mps_, limit);
    if (++obstacle_speed_clear_frames_ == 3) {
      obstacle_speed_target_mps_ = obstacle_speed_release_candidate_mps_;
      obstacle_speed_clear_frames_ = 0;
    }
  }
}

void PathFollow::UpdateObstacleSpeedLimit()
{
  if (!enable_navigation_recovery_) return;
  const auto now = node_->now();
  const double dt = std::clamp((now - obstacle_speed_updated_at_).seconds(), 0.0, 1.0 / RATE);
  obstacle_speed_updated_at_ = now;
  const double age = (now - obstacle_speed_limit_stamp_).seconds();
  const double target = std::min(obstacle_speed_target_mps_, UsingParams.Linear_max);
  const double receipt_age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - obstacle_speed_received_).count();
  // The sensor stamp includes scan + map processing latency. Do not confuse
  // that budget with the inter-message freshness needed to keep releasing.
  if (age < -0.1 || age > obstacle_speed_release_map_age_sec_ || receipt_age > 0.25) return;
  if (obstacle_speed_limit_mps_ < target)
    obstacle_speed_limit_mps_ = std::min(target, obstacle_speed_limit_mps_ + 0.4 * dt);
  if (obstacle_speed_limit_mps_ >= UsingParams.Linear_max &&
      obstacle_speed_target_mps_ == std::numeric_limits<double>::max()) {
    obstacle_speed_limit_mps_ = obstacle_speed_target_mps_;
  }
}

namespace
{
struct Binding { const char * name; double ControllerParams::* member; };
const Binding bindings[] = {
  {"desired_speed", &ControllerParams::desired_speed},
  {"max_acceleration", &ControllerParams::max_acceleration},
  {"max_deceleration", &ControllerParams::max_deceleration},
  {"max_angular_acceleration", &ControllerParams::max_angular_acceleration},
  {"riccati_tolerance", &ControllerParams::riccati_tolerance},
  {"riccati_max_iterations", &ControllerParams::riccati_max_iterations},
  {"alignment_threshold", &ControllerParams::alignment_threshold},
  {"alignment_gain", &ControllerParams::alignment_gain},
  {"curvature_alpha", &ControllerParams::curvature_alpha},
  {"Angular_max", &ControllerParams::Angular_max},
  {"angular_deadband_radps", &ControllerParams::angular_deadband_radps},
  {"skid_steer_angular_gain", &ControllerParams::skid_steer_angular_gain},
  {"Linear_max", &ControllerParams::Linear_max},
  {"Linear_min", &ControllerParams::Linear_min},
  {"turn_linear_limit", &ControllerParams::turn_linear_limit},
  {"d_stop", &ControllerParams::d_stop},
  {"w_threshold_sharp_turn", &ControllerParams::w_threshold_sharp_turn},
  {"w_threshold_gentle_turn", &ControllerParams::w_threshold_gentle_turn},
  {"odom_timeout_sec", &ControllerParams::odom_timeout_sec},
  {"path_timeout_sec", &ControllerParams::path_timeout_sec},
  {"tf_timeout_sec", &ControllerParams::tf_timeout_sec},
  {"localization_timeout_sec", &ControllerParams::localization_timeout_sec},
};
}

void PathFollow::GetParams()
{
  OdomSubTopic = parameter_policy::startup<std::string>(node_, "OdomSubTopic", "/odom_by_imu_gnss");
  PathSubTopic = parameter_policy::startup<std::string>(node_, "PathSubTopic", "/local_planning/pdt_path_in_map");
  global_path_topic_ = parameter_policy::startup<std::string>(
    node_, "global_planning_path_topic", "/global_planning/path");
  DesPointSubTopic = parameter_policy::startup<std::string>(node_, "DesPointSubTopic", "/move_base_simple/goal");
  CmdPubTopic = parameter_policy::startup<std::string>(node_, "CmdPubTopic", "/cmd_vel");
  BrakePubTopic = parameter_policy::startup<std::string>(node_, "BrakePubTopic", "/brake");
  parameter_policy::startup<std::string>(node_, "LocalizationSubTopic", "/ndt_out/ndt_pose");
  isMapPath_flag = parameter_policy::startup<bool>(node_, "isMapPath_flag", true);
  RATE = parameter_policy::startup<double>(node_, "RATE", 20.0);
  require_localization_pose_ = parameter_policy::startup<bool>(node_, "require_localization_pose", true);
  enable_curve_speed_preview_ = parameter_policy::startup<bool>(node_, "enable_curve_speed_preview", false);
  enable_terrain_trajectory_ = parameter_policy::startup<bool>(node_, "enable_terrain_trajectory", false);
  enable_terrain_speed_profile_ = parameter_policy::startup<bool>(node_, "enable_terrain_speed_profile", false);
  enable_curve_command_limits_ = parameter_policy::startup<bool>(node_, "enable_curve_command_limits", false);
  if (enable_curve_command_limits_ && !enable_terrain_speed_profile_)
    throw std::runtime_error("Curve command limits require enable_terrain_speed_profile");
  if (enable_terrain_speed_profile_ && !enable_terrain_trajectory_)
    throw std::runtime_error("Terrain speed profile requires enable_terrain_trajectory");
  terrain_map_timeout_sec_ = parameter_policy::startup<double>(node_, "terrain_map_timeout_sec", 0.5);
  obstacle_speed_release_map_age_sec_ = parameter_policy::startup<double>(
    node_, "obstacle_speed_release_map_age_sec", 0.25);
  if (obstacle_speed_release_map_age_sec_ < 0.25 || obstacle_speed_release_map_age_sec_ > 0.50)
    throw std::runtime_error("obstacle_speed_release_map_age_sec must be in [0.25, 0.50]");
  terrain_decel_limit_mps2_ = parameter_policy::startup<double>(node_, "terrain_decel_limit_mps2", 1.2);
  if (!std::isfinite(terrain_map_timeout_sec_) || terrain_map_timeout_sec_ <= 0.0 ||
      !std::isfinite(terrain_decel_limit_mps2_) || terrain_decel_limit_mps2_ <= 0.0)
    throw std::runtime_error("Terrain map timeout and deceleration must be positive and finite");
  enable_start_alignment_ = parameter_policy::startup<bool>(node_, "enable_start_alignment", false);
  alignment_max_drift_m_ = parameter_policy::startup<double>(node_, "alignment_max_drift_m", 0.10);
  if (alignment_max_drift_m_ <= 0.0 || alignment_max_drift_m_ > 0.50)
    throw std::runtime_error("alignment_max_drift_m must be in (0, 0.50]");
  alignment_max_odom_speed_mps_ = parameter_policy::startup<double>(
    node_, "alignment_max_odom_speed_mps", 0.05);
  alignment_max_map_age_sec_ = parameter_policy::startup<double>(
    node_, "alignment_max_map_age_sec", 0.35);
  if (alignment_max_odom_speed_mps_ <= 0 || alignment_max_odom_speed_mps_ > 0.08)
    throw std::runtime_error("alignment_max_odom_speed_mps must be in (0, 0.08]");
  alignment_wheel_feedback_ = parameter_policy::startup<bool>(node_, "alignment_wheel_feedback", false);
  alignment_max_ndt_age_sec_ = parameter_policy::startup<double>(node_, "alignment_max_ndt_age_sec", .35);
  if (!(alignment_max_map_age_sec_ > 0 && alignment_max_map_age_sec_ <= .50 &&
        alignment_max_ndt_age_sec_ > 0 && alignment_max_ndt_age_sec_ <= .50))
    throw std::runtime_error("alignment map and NDT age must be in (0, 0.50]");
  const bool explicit_recovery = parameter_policy::startup<bool>(node_, "enable_navigation_recovery", false);
  enable_navigation_recovery_ = enable_terrain_trajectory_ || explicit_recovery;
  if (enable_terrain_trajectory_ && !isMapPath_flag)
    throw std::runtime_error("Terrain trajectories require map-frame tracking");
  enable_ins_gap_fallback_ = parameter_policy::startup<bool>(node_, "enable_ins_gap_fallback", false);
  ins_gap_speed_limit_ = parameter_policy::startup<double>(node_, "ins_gap_speed_limit_mps", 0.5);
  if (ins_gap_speed_limit_ <= 0.0 || ins_gap_speed_limit_ > 2.0)
    throw std::runtime_error("ins_gap_speed_limit_mps must be in (0, 2] m/s");
  if (enable_ins_gap_fallback_ && !isMapPath_flag)
    throw std::runtime_error("INS gap fallback requires map-frame tracking");
  if (!std::isfinite(RATE) || RATE < 10.0 || RATE > 200.0)
    throw std::runtime_error("RATE must be in [10, 200] Hz");

  const ControllerParams defaults;
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = "Runtime tuning; validated as a complete candidate; applied next control cycle.";
  for (const auto & binding : bindings)
    node_->declare_parameter<double>(binding.name, defaults.*(binding.member), descriptor);
  node_->declare_parameter<std::vector<double>>("Q_Set", defaults.Q_Set, descriptor);
  node_->declare_parameter<std::vector<double>>("R_Set", defaults.R_Set, descriptor);
  UsingParams = ReadControllerParams();
  ValidateControllerParams(UsingParams);
  parameter_policy::reject_unused_overrides(node_);
  parameter_callback_ = node_->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & updates) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false;
      try {
        auto candidate = ReadControllerParams();
        for (const auto & update : updates) {
          bool found = update.get_name() == "Q_Set" || update.get_name() == "R_Set";
          if (update.get_name() == "Q_Set") candidate.Q_Set = update.as_double_array();
          if (update.get_name() == "R_Set") candidate.R_Set = update.as_double_array();
          for (const auto & binding : bindings) {
            if (update.get_name() == binding.name) {
              candidate.*(binding.member) = update.as_double();
              found = true;
              break;
            }
          }
          if (!found) throw std::runtime_error("Startup-only or unsupported parameter: " + update.get_name());
        }
        ValidateControllerParams(candidate);
        result.successful = true;
      } catch (const std::exception & error) {
        result.reason = error.what();
      }
      // Validation only: do not mutate controller copies before ROS commits the transaction.
      return result;
    });
}

ControllerParams PathFollow::ReadControllerParams() const
{
  ControllerParams params;
  for (const auto & binding : bindings)
    params.*(binding.member) = node_->get_parameter(binding.name).as_double();
  params.Q_Set = node_->get_parameter("Q_Set").as_double_array();
  params.R_Set = node_->get_parameter("R_Set").as_double_array();
  return params;
}

void PathFollow::ValidateControllerParams(const ControllerParams & p)
{
  for (const auto & binding : bindings) {
    const auto value = p.*(binding.member);
    if (!std::isfinite(value) || value < 0.0 || value > 10000.0)
      throw std::runtime_error(std::string(binding.name) + " must be finite and in [0, 10000]");
  }
  if (p.Q_Set.size() != 3 || p.R_Set.size() != 2)
    throw std::runtime_error("LQR requires Q_Set[3] and R_Set[2]");
  for (const auto & values : {p.Q_Set, p.R_Set})
    for (double value : values)
      if (!std::isfinite(value) || value <= 0 || value > 1e6)
        throw std::runtime_error("Q/R weights must be finite, positive and <= 1e6");
  if (p.Linear_max <= 0 || p.Linear_max > 2.0 || p.Linear_min != 0 ||
      p.desired_speed <= 0 || p.desired_speed > p.Linear_max ||
      p.turn_linear_limit > p.Linear_max || p.Angular_max <= 0 || p.Angular_max > 1.0 ||
      p.max_acceleration <= 0 || p.max_acceleration > 5 ||
      p.max_deceleration <= 0 || p.max_deceleration > 5 ||
      p.max_angular_acceleration <= 0 || p.max_angular_acceleration > 10 ||
      p.w_threshold_gentle_turn >= p.w_threshold_sharp_turn ||
      p.w_threshold_sharp_turn > p.Angular_max)
    throw std::runtime_error("Invalid LQR reference speed, physical limits or turning limits");
  if (p.angular_deadband_radps < 0.0 || p.angular_deadband_radps > 0.10 ||
      p.angular_deadband_radps >= p.Angular_max ||
      p.skid_steer_angular_gain < 1.0 || p.skid_steer_angular_gain > 2.5)
    throw std::runtime_error("Invalid skid-steer angular deadband or gain");
  if (p.riccati_tolerance <= 0 || p.riccati_tolerance > 0.1 ||
      p.riccati_max_iterations < 1 || p.riccati_max_iterations > 10000 ||
      std::floor(p.riccati_max_iterations) != p.riccati_max_iterations ||
      p.alignment_threshold <= 0 || p.alignment_threshold > 1.5 ||
      p.alignment_gain <= 0 || p.curvature_alpha <= 0 || p.curvature_alpha > 1 ||
      p.d_stop <= 0 || p.odom_timeout_sec <= 0 || p.path_timeout_sec <= 0 ||
      p.tf_timeout_sec <= 0 || p.localization_timeout_sec <= 0 ||
      p.odom_timeout_sec > 10 || p.path_timeout_sec > 10 ||
      p.tf_timeout_sec > 10 || p.localization_timeout_sec > 10)
    throw std::runtime_error("Invalid LQR solver, alignment or timeout parameters");
}

void PathFollow::RefreshParameters()
{
  // Production uses a single executor. Read only committed parameters after spin_some().
  const auto committed = ReadControllerParams();
  bool changed = committed.Q_Set != UsingParams.Q_Set || committed.R_Set != UsingParams.R_Set;
  for (const auto & binding : bindings)
    changed = changed || committed.*(binding.member) != UsingParams.*(binding.member);
  if (changed) {
    UsingParams = committed;
    ResetControl();  // Clear LQR reference history; task identity and REACHED latch remain intact.
    RCLCPP_INFO(node_->get_logger(), "Committed controller parameters applied; LQR reference history reset");
  }
}

void PathFollow::OdomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  input_timing_->odom_received(msg->header.stamp);
  odom_flag = false;
  if (!std::isfinite(msg->twist.twist.linear.x)) return;
  try
  {
    const auto tfs = buffer_.lookupTransform("map", "veh", rclcpp::Time(0));
    nominal_state_.x = static_cast<float>(tfs.transform.translation.x);
    nominal_state_.y = static_cast<float>(tfs.transform.translation.y);
    nominal_state_.z = static_cast<float>(tfs.transform.translation.z);
    nominal_state_.yaw = static_cast<float>(tf2::getYaw(tfs.transform.rotation));
    if (!std::isfinite(nominal_state_.x + nominal_state_.y + nominal_state_.z + nominal_state_.yaw)) return;
    measured_linear_ = static_cast<float>(msg->twist.twist.linear.x);
    tf_stamp_ = tfs.header.stamp;
  }
  catch (const tf2::TransformException & e)
  {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "%s", e.what());
    return;
  }

  odom_stamp_ = msg->header.stamp;
  odom_received_ = std::chrono::steady_clock::now();
  odom_flag = true;
  input_timing_->odom_accepted(msg->header.stamp);
}

void PathFollow::PathCallback(const nav_msgs::msg::Path & msg)
{
  if (!desPose_flag || control_state_ == ControlState::Reached) return;
  // Local paths retain the originating goal stamp; periodic updates cannot revive an old task.
  if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000) {
    path_flag = false; SetStopState(ControlState::Blocked, "invalid path timestamp"); return;
  }
  if (rclcpp::Time(msg.header.stamp) != rclcpp::Time(goal_stamp_)) return;
  const bool previous_path_valid = path_flag;
  path_flag = false;
  path_ref_candidate_.clear();
  if (normalize_frame_id(msg.header.frame_id) != (isMapPath_flag ? "map" : "veh")) {
    SetStopState(ControlState::Blocked, "path frame mismatch"); return;
  }
  for (const auto & pose : msg.poses) {
    PathNode point;
    point.x = pose.pose.position.x; point.y = pose.pose.position.y;
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      SetStopState(ControlState::Blocked, "non-finite path"); return;
    }
    if (path_ref_candidate_.empty() ||
        std::hypot(point.x - path_ref_candidate_.back().x, point.y - path_ref_candidate_.back().y) >
        1e-4) {
      path_ref_candidate_.push_back(point);
    }
  }
  if (path_ref_candidate_.size() < 2) {
    SetStopState(ControlState::Blocked, "planner has no valid trajectory"); return;
  }
  const auto path_goal_ns = rclcpp::Time(goal_stamp_).nanoseconds();
  const bool new_goal = path_goal_ns != trajectory_goal_stamp_ns_;
  const bool same_geometry = std::equal(
    path_ref.begin(), path_ref.end(), path_ref_candidate_.begin(), path_ref_candidate_.end(),
    [](const PathNode & a, const PathNode & b) {return a.x == b.x && a.y == b.y;});
  if (new_goal || !previous_path_valid || !same_geometry) {
    ++trajectory_revision_;
    trajectory_goal_stamp_ns_ = path_goal_ns;
    trajectory_event_stamp_ns_ = node_->now().nanoseconds();
    trajectory_event_ = new_goal ? "new_goal" :
      (!previous_path_valid ? "reacquired" : "geometry_changed");
  }
  path_ref.swap(path_ref_candidate_);
  // Arc-length geometry; never fit y=f(x) or alter the collision-checked XY path.
  for (std::size_t i = 0; i < path_ref.size(); ++i) {
    const std::size_t a = i == 0 ? 0 : i-1;
    const std::size_t b = i+1 < path_ref.size() ? i+1 : i;
    path_ref[i].yaw = std::atan2(path_ref[b].y-path_ref[a].y, path_ref[b].x-path_ref[a].x);
    if (path_ref.size() >= 3) {
      const std::size_t m = std::max<std::size_t>(1, std::min(i, path_ref.size()-2));
      const auto & p0=path_ref[m-1]; const auto & p1=path_ref[m]; const auto & p2=path_ref[m+1];
      const double ax=p1.x-p0.x, ay=p1.y-p0.y, bx=p2.x-p1.x, by=p2.y-p1.y;
      const double denom=std::hypot(ax,ay)*std::hypot(bx,by)*std::hypot(p2.x-p0.x,p2.y-p0.y);
      path_ref[i].kappa = denom > 1e-9 ? 2*(ax*by-ay*bx)/denom : 0.0;
    }
  }
  path_received_ = std::chrono::steady_clock::now();
  path_flag = true;

  for (std::size_t i = 0; i < path_ref.size(); ++i)
  {
    if (i == 0)
    {
      path_ref[i].s = 0.0f;
    }
    else
    {
      path_ref[i].s = path_ref[i - 1].s + static_cast<float>(
        std::hypot(path_ref[i].y - path_ref[i - 1].y, path_ref[i].x - path_ref[i - 1].x));
    }
  }
}

void PathFollow::DesPointCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msgPtr)
{
  if (msgPtr->header.stamp.sec < 0 || msgPtr->header.stamp.nanosec >= 1000000000 ||
      (msgPtr->header.stamp.sec == 0 && msgPtr->header.stamp.nanosec == 0) ||
      !std::isfinite(msgPtr->pose.position.x + msgPtr->pose.position.y)) {
    path_flag = false;
    desPose_flag = false;
    SetStopState(ControlState::Waiting, "goal requires a timestamp and finite coordinates");
    return;
  }
  if (rclcpp::Time(msgPtr->header.stamp) <= rclcpp::Time(goal_stamp_)) return;
  curve_ = {};
  terrain_map_stamp_ = builtin_interfaces::msg::Time();
  terrain_profile_s_.clear();
  terrain_profile_speeds_.clear();
  if (enable_terrain_speed_profile_) active_terrain_target_speed_mps_ = 0.0;
  desPose_flag = false;
  path_flag = false;
  SetStopState(ControlState::Waiting, "waiting for this goal's trajectory");
  const std::string frame_id = normalize_frame_id(msgPtr->header.frame_id);
  if (frame_id != "map")
  {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "Tracking suggests publishing the goal in the map frame.");
  }

  if (frame_id == "map")
  {
    des_pose_msg = *msgPtr;
  }
  else
  {
    try
    {
      const auto transform = buffer_.lookupTransform("map", frame_id, rclcpp::Time(0));
      geometry_msgs::msg::PoseStamped transformed;
      tf2::doTransform(*msgPtr, transformed, transform);
      transformed.header.stamp = msgPtr->header.stamp;
      des_pose_msg = transformed;
    }
    catch (const tf2::TransformException & e)
    {
      RCLCPP_WARN(node_->get_logger(), "TF error while transforming goal: %s", e.what());
      return;
    }
  }

  RCLCPP_INFO(
    node_->get_logger(), "Goal received in frame [%s]: x=%.3f y=%.3f",
    des_pose_msg.header.frame_id.c_str(),
    des_pose_msg.pose.position.x,
    des_pose_msg.pose.position.y);
  goal_stamp_ = msgPtr->header.stamp;
  replan_steering_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  desPose_flag = true;
}

std::string PathFollow::normalize_frame_id(std::string frame_id)
{
  if (!frame_id.empty() && frame_id.front() == '/')
  {
    frame_id.erase(frame_id.begin());
  }
  return frame_id;
}
