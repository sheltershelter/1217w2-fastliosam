#include "tracking/path_follow.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>

void PathFollow::BeginCycle()
{
  input_timing_->begin_cycle();
  tracking_sample_ = TrackingSample{};
  heading_alignment_cycle_ = false;
  UpdateObstacleSpeedLimit();
}

void PathFollow::MarkLimit(Limit reason)
{
  tracking_sample_.limit_mask |= std::uint32_t{1} << static_cast<unsigned>(reason);
}

double PathFollow::RecordLimit(Limit reason, double before, double after)
{
  if (before != after) MarkLimit(reason);
  return after;
}

const char * PathFollow::ControlStateName() const
{
  static const char * names[] = {"WAITING", "TRACKING", "BLOCKED", "REACHED"};
  return names[static_cast<int>(control_state_)];
}

void PathFollow::PubCmd(bool mustDoStop)
{
  if (!mustDoStop && !stop_flag && using_ins_gap_fallback_ && !FallbackPermissionFresh())
    SetStopState(ControlState::Blocked, "INS gap fallback expired before command publish");
  if (!mustDoStop && start_alignment_cycle_ && !StartAlignmentInputsFresh())
    SetStopState(ControlState::Blocked, "start alignment expired before command publish");
  if (!std::isfinite(cmd.linear.x) || !std::isfinite(cmd.angular.z))
    SetStopState(ControlState::Blocked, "non-finite command");
  if (stop_flag || mustDoStop || control_state_ != ControlState::Tracking)
  {
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;
    brake.data = true;
    const auto reason = control_state_ == ControlState::Reached ? Limit::GoalReached :
      (control_state_ == ControlState::Waiting ? Limit::Waiting : Limit::ProtectionStop);
    MarkLimit(reason);
  }
  else
  {
    const bool slow = curve_.active && !start_alignment_cycle_;
    const double yaw_limit = slow ? std::min(UsingParams.Angular_max, curve_.yaw_rate) : UsingParams.Angular_max;
    cmd.angular.z = RecordLimit(Limit::AngularMax, cmd.angular.z,
      std::clamp(cmd.angular.z, -yaw_limit, yaw_limit));
    const bool replan_transition = node_->now() < replan_steering_until_;
    const double angular_acceleration = replan_transition ?
      std::min(0.30, UsingParams.max_angular_acceleration) : UsingParams.max_angular_acceleration;
    const double dw = (slow ? std::min(angular_acceleration, curve_.yaw_acceleration) :
                             angular_acceleration) / RATE;
    cmd.angular.z = RecordLimit(Limit::AngularAcceleration, cmd.angular.z,
      std::max(last_published_angular_-dw,std::min(cmd.angular.z,last_published_angular_+dw)));
    // New hard limits take priority over the normal ramp.
    cmd.angular.z = RecordLimit(Limit::AngularMax, cmd.angular.z,
      std::clamp(cmd.angular.z, -yaw_limit, yaw_limit));
    if (start_alignment_cycle_) {
      cmd.linear.x = 0.0;
      cmd.angular.z = std::clamp(cmd.angular.z, -0.18, 0.18);
    } else {
      SteeringLinearAttenuation();
      // Command slew is subordinate to braking, obstacle and hard speed limits.
      const double normal_lower = std::max(0.0, last_published_linear_ - UsingParams.max_deceleration/RATE);
      // A large heading error requests a stop before alignment. Keep the
      // normal braking capability while preserving angular rate and slew caps.
      const double lower = slow && !heading_alignment_cycle_ ?
        std::max(normal_lower, last_published_linear_ - curve_.acceleration/RATE) : normal_lower;
      const double upper = LinearRampUpper();
      cmd.linear.x = RecordLimit(Limit::LinearAcceleration, cmd.linear.x,
        std::min(cmd.linear.x, upper));
      cmd.linear.x = RecordLimit(Limit::LinearDeceleration, cmd.linear.x,
        std::max(lower, cmd.linear.x));
      cmd.linear.x = RecordLimit(Limit::SteeringHardCap, cmd.linear.x,
        std::min(cmd.linear.x, steering_linear_ceiling_));
      if (enable_navigation_recovery_ && replan_speed_limit_.header.stamp == goal_stamp_)
        cmd.linear.x = RecordLimit(Limit::ReplanHold, cmd.linear.x,
          std::min(cmd.linear.x, std::max(normal_lower, replan_speed_limit_.twist.linear.x)));
      cmd.linear.x = RecordLimit(Limit::ObstacleApproach, cmd.linear.x,
        std::min(cmd.linear.x, obstacle_speed_limit_mps_));
      if (enable_terrain_trajectory_)
        cmd.linear.x = RecordLimit(Limit::TerrainPreview, cmd.linear.x,
          std::min(cmd.linear.x, TerrainSpeedCeiling()));
      if (using_ins_gap_fallback_)
        cmd.linear.x = RecordLimit(Limit::InsGapSpeedCap, cmd.linear.x,
          std::min(cmd.linear.x, ins_gap_speed_limit_));
    }
    brake.data = false;
  }

  RCLCPP_INFO_THROTTLE(
    node_->get_logger(), *node_->get_clock(), 250,
    "[4] cmd_v = %.3f ; cmd_w = %.3f", cmd.linear.x, cmd.angular.z);

  std_msgs::msg::String status;
  status.data = std::string(ControlStateName()) + ": " + stop_reason_;
  if (!brake.data && using_ins_gap_fallback_) status.data += "INS gap fallback";
  if (!brake.data && start_alignment_cycle_) status.data += "start alignment";
  StatusPub->publish(status);
  CmdPub->publish(cmd);
  last_published_linear_ = cmd.linear.x;
  last_published_angular_ = cmd.angular.z;
  BrakePub->publish(brake);
}

void PathFollow::PublishTrackingMetrics()
{
  if (tracking_metrics_pub_->get_subscription_count() == 0) return;

  static const char * limit_names[] = {
    "linear_max", "stopping_distance", "curvature_yaw_rate", "heading_alignment",
    "nonnegative_linear", "angular_max", "angular_acceleration", "steering_attenuation",
    "linear_acceleration", "linear_deceleration", "steering_hard_cap", "protection_stop",
    "goal_reached", "waiting", "ins_gap_speed_cap", "curve_speed_preview", "obstacle_approach", "terrain_preview",
    "replan_hold"
  };
  static_assert(sizeof(limit_names) / sizeof(limit_names[0]) == static_cast<unsigned>(Limit::Count),
    "Each speed limit requires a diagnostic name");
  std::ostringstream json;
  json.imbue(std::locale::classic());
  json << std::setprecision(9) << std::boolalpha
       << "{\"stamp_ns\":" << node_->now().nanoseconds()
       << ",\"goal_stamp_ns\":" << (desPose_flag ? rclcpp::Time(goal_stamp_).nanoseconds() : 0)
       << ",\"state\":" << std::quoted(ControlStateName())
       << ",\"stop_reason\":" << std::quoted(stop_reason_)
       << ",\"brake\":" << brake.data
       << ",\"ins_gap_fallback\":" << (!brake.data && using_ins_gap_fallback_)
       << ",\"start_alignment\":" << (!brake.data && start_alignment_cycle_)
       << ",\"trajectory_accepted\":" << path_flag
       << ",\"trajectory_point_count\":" << (path_flag ? path_ref.size() : 0)
       << ",\"trajectory_revision\":" << trajectory_revision_
       << ",\"trajectory_goal_stamp_ns\":" << trajectory_goal_stamp_ns_
       << ",\"trajectory_event_stamp_ns\":" << trajectory_event_stamp_ns_
       << ",\"trajectory_event\":" << std::quoted(trajectory_event_);
  auto number = [&json](const char * key, double value) {
    json << ",\"" << key << "\":";
    if (std::isfinite(value)) json << value;
    else json << "null";
  };
  number("lateral_error_m", tracking_sample_.lateral_error);
  number("heading_error_rad", tracking_sample_.heading_error);
  number("reference_curvature_inv_m", tracking_sample_.curvature);
  number("filtered_curvature_inv_m", tracking_sample_.filtered_curvature);
  number("preview_speed_limit_mps", tracking_sample_.preview_speed_limit);
  if (enable_terrain_trajectory_) number("terrain_target_speed_mps", active_terrain_target_speed_mps_);
  number("obstacle_speed_limit_mps", obstacle_speed_limit_mps_ < std::numeric_limits<double>::max() ?
    obstacle_speed_limit_mps_ : std::numeric_limits<double>::quiet_NaN());
  number("reference_speed_mps", tracking_sample_.reference_speed);
  number("goal_distance_m", tracking_sample_.goal_distance);
  number("command_linear_mps", cmd.linear.x);
  number("command_angular_radps", cmd.angular.z);
  json << ",\"limit_reasons\":[";
  bool first = true;
  for (unsigned i = 0; i < static_cast<unsigned>(Limit::Count); ++i) {
    if ((tracking_sample_.limit_mask & (std::uint32_t{1} << i)) == 0) continue;
    if (!first) json << ',';
    json << std::quoted(limit_names[i]);
    first = false;
  }
  json << "],\"lqr_q\":[" << UsingParams.Q_Set[0] << ',' << UsingParams.Q_Set[1] << ','
       << UsingParams.Q_Set[2] << "],\"lqr_r\":[" << UsingParams.R_Set[0] << ','
       << UsingParams.R_Set[1] << "]}";
  std_msgs::msg::String msg;
  msg.data = json.str();
  tracking_metrics_pub_->publish(msg);
}
