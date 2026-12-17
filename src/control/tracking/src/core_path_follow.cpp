#include "tracking/path_follow.h"
#include "tracking/lqr_solver.hpp"
#include "tracking/skid_steer_shaper.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
constexpr double kPlannerLease = 0.20;

bool ValidStamp(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec >= 0 && stamp.nanosec < 1000000000 && (stamp.sec || stamp.nanosec);
}
}

void PathFollow::ResetControl()
{
  cmd = geometry_msgs::msg::Twist();
  previous_curvature_ = 0.0;
  aim_num = -1;
}

void PathFollow::SetStopState(ControlState state, const std::string & reason)
{
  if (control_state_ != state || !stop_flag) ResetControl();
  control_state_ = state;
  stop_flag = true;
  stop_reason_ = reason;
}

bool PathFollow::CallbackFlag()
{
  using_ins_gap_fallback_ = false;
  start_alignment_cycle_ = false;
  if (control_state_ == ControlState::Reached) return false;
  if (!desPose_flag) { SetStopState(ControlState::Waiting, "waiting for a stamped goal"); return false; }
  const auto now = std::chrono::steady_clock::now();
  auto fresh = [&](const builtin_interfaces::msg::Time & stamp,
                   std::chrono::steady_clock::time_point received, double limit) {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000) return false;
    const double age = (node_->now() - rclcpp::Time(stamp)).seconds();
    return age >= -0.1 && age <= limit &&
      std::chrono::duration<double>(now - received).count() <= limit;
  };
  if (!odom_flag) {
    SetStopState(ControlState::Blocked, "no valid odometry/TF pair received"); return false;
  }
  const bool odom_fresh = fresh(odom_stamp_, odom_received_, UsingParams.odom_timeout_sec);
  if (fallback_sub_ && !SelectPlannerNavigationMode(odom_fresh)) return false;
  if (!using_ins_gap_fallback_) {
    if (!odom_fresh) {
      SetStopState(ControlState::Blocked, "odometry is stale"); return false;
    }
    if (!fresh(tf_stamp_, odom_received_, UsingParams.tf_timeout_sec)) {
      SetStopState(ControlState::Blocked, "map -> veh TF is stale"); return false;
    }
    if (require_localization_pose_ && !localization_flag_) {
      SetStopState(ControlState::Blocked, "NDT pose is missing or invalid"); return false;
    }
    if (require_localization_pose_ &&
        !fresh(localization_stamp_, localization_received_, UsingParams.localization_timeout_sec)) {
      SetStopState(ControlState::Blocked, "NDT pose is stale"); return false;
    }
    state_now = nominal_state_;
  }
  const double goal_distance = std::hypot(
    state_now.x - des_pose_msg.pose.position.x, state_now.y - des_pose_msg.pose.position.y);
  tracking_sample_.goal_distance = goal_distance;
  if (isMapPath_flag && goal_distance <= UsingParams.d_stop) {
    SetStopState(ControlState::Reached, "goal reached; waiting for a new goal"); return false;
  }
  if (enable_start_alignment_ && fallback_sub_ && planner_mode_.mode == NavigationFallback::START_ALIGNMENT) {
    if (!StartAlignmentInputsFresh()) {
      SetStopState(ControlState::Blocked, "start alignment feedback, pose or permission invalid");
      return false;
    }
    start_alignment_cycle_ = true;
    control_state_ = ControlState::Tracking;
    stop_flag = false;
    stop_reason_.clear();
    return true;
  }
  const double path_timeout = using_ins_gap_fallback_ ?
    std::min(UsingParams.path_timeout_sec, kPlannerLease) : UsingParams.path_timeout_sec;
  if (!path_flag || std::chrono::duration<double>(now - path_received_).count() > path_timeout) {
    SetStopState(ControlState::Blocked, "trajectory missing or stale"); return false;
  }
  if (enable_terrain_trajectory_ && !fresh(terrain_map_stamp_, path_received_, terrain_map_timeout_sec_)) {
    SetStopState(ControlState::Blocked, "terrain trajectory map is stale"); return false;
  }
  control_state_ = ControlState::Tracking;
  stop_flag = false;
  stop_reason_.clear();
  return true;
}

bool PathFollow::SelectPlannerNavigationMode(bool odom_fresh)
{
  const auto & mode = planner_mode_;
  const auto now = node_->now();
  const double received_age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - planner_mode_received_).count();
  if (mode.goal_stamp != goal_stamp_ || !ValidStamp(mode.issued_at) || !ValidStamp(mode.valid_until) ||
      mode.mode == NavigationFallback::BLOCKED || now >= rclcpp::Time(mode.valid_until) ||
      std::abs((now - rclcpp::Time(mode.issued_at)).seconds()) > kPlannerLease ||
      received_age > kPlannerLease) {
    SetStopState(ControlState::Blocked, "planner navigation permission unavailable");
    return false;
  }
  if ((mode.mode == NavigationFallback::NORMAL ||
      (mode.mode == NavigationFallback::START_ALIGNMENT && enable_start_alignment_)) && odom_fresh) return true;
  const auto & pose = mode.ndt_pose;
  if ((mode.mode != NavigationFallback::NORMAL && mode.mode != NavigationFallback::INS_GAP) ||
      !FallbackPermissionFresh() ||
      pose.header.frame_id != "map" || !ValidStamp(pose.header.stamp)) {
    SetStopState(ControlState::Blocked, "INS gap fallback expired or unavailable");
    return false;
  }
  state_now.x = pose.pose.position.x;
  state_now.y = pose.pose.position.y;
  state_now.z = pose.pose.position.z;
  state_now.yaw = tf2::getYaw(pose.pose.orientation);
  if (!std::isfinite(state_now.x + state_now.y + state_now.z + state_now.yaw)) {
    SetStopState(ControlState::Blocked, "invalid fallback pose");
    return false;
  }
  using_ins_gap_fallback_ = true;
  return true;
}

bool PathFollow::FallbackPermissionFresh() const
{
  const auto & mode = planner_mode_;
  if (!ValidStamp(mode.issued_at) || !ValidStamp(mode.fallback_valid_until)) return false;
  const auto deadline = rclcpp::Time(mode.fallback_valid_until);
  const auto received_age = std::chrono::steady_clock::now() - planner_mode_received_;
  return node_->now() < deadline && std::chrono::duration<double>(received_age).count() <
    (deadline - rclcpp::Time(mode.issued_at)).seconds();
}

bool PathFollow::StartAlignmentInputsFresh() const
{
  const auto & m = planner_mode_;
  const auto & target = m.ndt_pose;
  if (alignment_wheel_feedback_) {
    if (!alignment_wheel_valid_ || !ValidStamp(alignment_wheel_stamp_)) return false;
    const auto age = (node_->now() - rclcpp::Time(alignment_wheel_stamp_)).seconds();
    if (age < -.02 || age >= .25 || alignment_wheel_speed_ > .10 ||
        std::chrono::steady_clock::now() - alignment_wheel_received_ >= std::chrono::milliseconds(250))
      return false;
  } else if (!(std::abs(measured_linear_) <= alignment_max_odom_speed_mps_)) return false;
  if (m.mode != NavigationFallback::START_ALIGNMENT || m.goal_stamp != goal_stamp_ ||
      !ValidStamp(m.valid_until) || !ValidStamp(m.issued_at) || !ValidStamp(target.header.stamp) ||
      target.header.frame_id != "map" || !ValidStamp(tf_stamp_) || !ValidStamp(localization_stamp_) ||
      !localization_flag_ || !alignment_global_route_valid_ || last_global_path_goal_ != rclcpp::Time(goal_stamp_)) return false;
  const auto now = node_->now();
  const double issued_age = (now - rclcpp::Time(m.issued_at)).seconds();
  const double map_age = (now - rclcpp::Time(target.header.stamp)).seconds();
  const auto & p = target.pose.position;
  const auto & q = target.pose.orientation;
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  const double drift = std::hypot(state_now.x-p.x, state_now.y-p.y);
  if (!(issued_age >= -0.02 && issued_age < kPlannerLease && now < rclcpp::Time(m.valid_until) &&
    map_age >= -0.02 && map_age <= alignment_max_map_age_sec_ &&
    std::abs((now - rclcpp::Time(tf_stamp_)).seconds()) <= alignment_max_ndt_age_sec_ &&
    std::abs((now - rclcpp::Time(localization_stamp_)).seconds()) <= alignment_max_ndt_age_sec_ &&
    std::chrono::duration<double>(std::chrono::steady_clock::now() - planner_mode_received_).count() < kPlannerLease &&
    std::isfinite(norm) && std::abs(norm-1) < 0.01 &&
    drift <= alignment_max_drift_m_)) return false;
  // A lease covers the fixed pivot and the vehicle at the checked grid stamp.
  // A newer pose far from both must wait for a new sweep, even inside 0.50 m.
  if (alignment_max_drift_m_ <= 0.10 || drift <= 0.05) return true;
  try {
    const auto tf = buffer_.lookupTransform("map", "veh", rclcpp::Time(target.header.stamp));
    const auto & checked = tf.transform.translation;
    return std::hypot(state_now.x-checked.x, state_now.y-checked.y) <= 0.05;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

double PathFollow::InterpolateTerrainProfileSpeed(double station) const
{
  if (terrain_profile_s_.size() < 2) return terrain_target_speed_mps_;
  if (station <= terrain_profile_s_.front()) return terrain_profile_speeds_.front();
  if (station >= terrain_profile_s_.back()) return terrain_profile_speeds_.back();
  const auto upper = std::upper_bound(terrain_profile_s_.begin(), terrain_profile_s_.end(), station);
  const auto i = static_cast<std::size_t>(upper - terrain_profile_s_.begin());
  const double span = terrain_profile_s_[i] - terrain_profile_s_[i - 1];
  const double t = span > 1e-9 ? (station - terrain_profile_s_[i - 1]) / span : 0.0;
  return (1.0 - t) * terrain_profile_speeds_[i - 1] + t * terrain_profile_speeds_[i];
}

double PathFollow::TerrainSpeedCeiling() const
{
  const double decrement = std::max(UsingParams.max_deceleration, terrain_decel_limit_mps2_) / RATE;
  const double ceiling = std::max(active_terrain_target_speed_mps_, last_published_linear_ - decrement);
  return curve_.active ? std::min(curve_.speed, ceiling) : ceiling;
}

double PathFollow::LinearRampUpper() const
{
  const double acceleration = curve_.active ?
    std::min(UsingParams.max_acceleration, curve_.acceleration) : UsingParams.max_acceleration;
  return last_published_linear_ + acceleration / RATE;
}

bool PathFollow::ComputeLqrCommand()
{
  if (start_alignment_cycle_) {
    double error = std::remainder(tf2::getYaw(planner_mode_.ndt_pose.pose.orientation) - state_now.yaw, 2*M_PI);
    // Do not flip direction on noise at the antipodal heading.
    if (std::abs(error) > 2.95 && std::abs(last_published_angular_) > 0.01)
      error = std::copysign(std::abs(error), last_published_angular_);
    cmd = geometry_msgs::msg::Twist();
    if (std::abs(error) > 15.0 * M_PI / 180.0)
      cmd.angular.z = std::clamp(error * 0.7, -0.18, 0.18);
    tracking_sample_.heading_error = error;
    return true;
  }
  if (stop_flag || path_ref.size() < 2) { Stop(); return false; }
  // Project onto a segment instead of selecting near_index+1 (unsafe at the tail).
  const double x = isMapPath_flag ? state_now.x : 0.0;
  const double y = isMapPath_flag ? state_now.y : 0.0;
  const double yaw = isMapPath_flag ? state_now.yaw : 0.0;
  double best = std::numeric_limits<double>::infinity(), station = 0;
  std::size_t segment = 0;
  for (std::size_t i=0; i+1<path_ref.size(); ++i) {
    const auto & a=path_ref[i]; const auto & b=path_ref[i+1];
    const double dx=b.x-a.x, dy=b.y-a.y, len2=dx*dx+dy*dy;
    if (len2 < 1e-10) continue;
    const double t=std::max(0.0,std::min(1.0,((x-a.x)*dx+(y-a.y)*dy)/len2));
    const double distance=std::hypot(x-a.x-t*dx,y-a.y-t*dy);
    if (distance < best) { best=distance; station=a.s+t*std::sqrt(len2); segment=i; }
  }
  if (!std::isfinite(best)) { Stop(); return false; }
  if (enable_terrain_trajectory_) active_terrain_target_speed_mps_ = InterpolateTerrainProfileSpeed(station);
  const auto & projection_start = path_ref[segment];
  const auto & projection_end = path_ref[segment + 1];
  const double dx = projection_end.x - projection_start.x;
  const double dy = projection_end.y - projection_start.y;
  tracking_sample_.lateral_error =
    (dx * (y - projection_start.y) - dy * (x - projection_start.x)) / std::hypot(dx, dy);
  const double remaining=path_ref.back().s-station;
  if (remaining < 0.05 && std::hypot(x-path_ref.back().x,y-path_ref.back().y)<0.15) {
    SetStopState(ControlState::Blocked,"local trajectory consumed before task goal"); return false;
  }
  double v = RecordLimit(Limit::LinearMax, UsingParams.desired_speed,
    std::min(UsingParams.desired_speed, UsingParams.Linear_max));
  v = RecordLimit(Limit::ObstacleApproach, v, std::min(v, obstacle_speed_limit_mps_));
  if (enable_navigation_recovery_ && replan_speed_limit_.header.stamp == goal_stamp_)
    v = RecordLimit(Limit::ReplanHold, v, std::min(v, replan_speed_limit_.twist.linear.x));
  if (enable_terrain_trajectory_)
    v = RecordLimit(Limit::TerrainPreview, v, std::min(v, TerrainSpeedCeiling()));
  if (using_ins_gap_fallback_)
    v = RecordLimit(Limit::InsGapSpeedCap, v, std::min(v, ins_gap_speed_limit_));
  // Use the same reachable speed for yaw feedforward as for the final command.
  // Repeated station-zero profiles must not reset the ramp to odometry speed.
  if (curve_.active)
    v = RecordLimit(Limit::LinearAcceleration, v, std::min(v, LinearRampUpper()));
  const double goal_distance=std::hypot(state_now.x-des_pose_msg.pose.position.x,
                                       state_now.y-des_pose_msg.pose.position.y);
  // Brake toward the geometric endpoint. CallbackFlag captures the d_stop goal
  // region; braking toward its outer boundary would approach it asymptotically
  // with an uncontrollable zero-speed lateral model just outside that region.
  const double stopping_distance=std::min(remaining,goal_distance);
  v = RecordLimit(Limit::StoppingDistance, v,
    std::min(v, std::sqrt(2*UsingParams.max_deceleration*stopping_distance)));
  if (v < 1e-4) { SetStopState(ControlState::Blocked,"no forward reference distance"); return false; }
  if (enable_curve_speed_preview_) {
    tracking_sample_.preview_speed_limit = PreviewCurveSpeedLimit(segment, station);
    v = RecordLimit(Limit::CurveSpeedPreview, v, std::min(v, tracking_sample_.preview_speed_limit));
  }
  const double dt=1.0/RATE;
  // One time-step forward reference: retain old feedforward without the PID's multi-metre lookahead.
  const double target_s=std::min<double>(path_ref.back().s,station+v*dt);
  while(segment+2<path_ref.size() && path_ref[segment+1].s<target_s) ++segment;
  const auto & a=path_ref[segment]; const auto & b=path_ref[segment+1];
  const double ds=b.s-a.s;
  if (ds <= 1e-8) { Stop(); return false; }
  const double t=std::max(0.0,std::min(1.0,(target_s-a.s)/ds));
  const double heading=std::atan2(b.y-a.y,b.x-a.x);
  const double heading_error=scout_lqr::angle(heading-yaw);
  const double curvature=a.kappa*(1-t)+b.kappa*t;
  tracking_sample_.heading_error = heading_error;
  tracking_sample_.curvature = curvature;
  if (std::abs(heading_error)>UsingParams.alignment_threshold) {
    heading_alignment_cycle_ = true;
    MarkLimit(Limit::HeadingAlignment);
    tracking_sample_.reference_speed = 0.0;
    cmd.linear.x=0;
    cmd.angular.z=UsingParams.alignment_gain*heading_error;
    return true;
  }
  previous_curvature_=UsingParams.curvature_alpha*curvature+
                      (1-UsingParams.curvature_alpha)*previous_curvature_;
  if (std::abs(previous_curvature_)>1e-6)
    v = RecordLimit(Limit::Curvature, v,
      std::min(v, UsingParams.Angular_max/std::abs(previous_curvature_)));
  tracking_sample_.filtered_curvature = previous_curvature_;
  tracking_sample_.reference_speed = v;
  const Eigen::Vector3d state(x,y,yaw), reference(a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),heading);
  const Eigen::Vector2d feedforward(v,v*previous_curvature_);
  const Eigen::Vector3d q(UsingParams.Q_Set[0],UsingParams.Q_Set[1],UsingParams.Q_Set[2]);
  const Eigen::Vector2d r(UsingParams.R_Set[0],UsingParams.R_Set[1]);
  Eigen::Vector2d output;
  if (!scout_lqr::solve(state,reference,feedforward,q,r,dt,
      static_cast<int>(UsingParams.riccati_max_iterations),UsingParams.riccati_tolerance,output,curve_.active)) {
    SetStopState(ControlState::Blocked,"LQR Riccati solver failed or did not converge"); return false;
  }
  cmd.linear.x = RecordLimit(Limit::NonnegativeLinear, output[0], std::max(0.0,output[0]));
  cmd.angular.z = tracking_shaper::shape_angular_command(
    output[1], UsingParams.angular_deadband_radps, UsingParams.skid_steer_angular_gain);
  return true;
}

double PathFollow::SteeringGain(double angular_speed) const
{
  const double magnitude = std::abs(angular_speed);
  if (magnitude >= UsingParams.w_threshold_sharp_turn) return 0.0;
  if (magnitude <= UsingParams.w_threshold_gentle_turn) return 1.0;
  return (UsingParams.w_threshold_sharp_turn - magnitude) /
         (UsingParams.w_threshold_sharp_turn - UsingParams.w_threshold_gentle_turn);
}

double PathFollow::PreviewCurveSpeedLimit(std::size_t segment, double station) const
{
  const auto steady_speed_limit = [this](double curvature) {
    const double magnitude = std::abs(curvature);
    if (magnitude < 1e-6) return UsingParams.Linear_max;
    double lower = 0.0;
    double upper = std::min(UsingParams.Linear_max, UsingParams.Angular_max / magnitude);
    // The steering ceiling is nonincreasing in speed for a fixed curvature.
    for (int iteration = 0; iteration < 24; ++iteration) {
      const double speed = (lower + upper) * 0.5;
      const double ceiling = UsingParams.turn_linear_limit +
        (UsingParams.Linear_max - UsingParams.turn_linear_limit) * SteeringGain(speed * magnitude);
      if (speed <= ceiling) lower = speed;
      else upper = speed;
    }
    return lower;
  };

  const auto & start = path_ref[segment];
  const auto & end = path_ref[segment + 1];
  const double length = end.s - start.s;
  double curvature_magnitude = std::max(std::abs(start.kappa), std::abs(end.kappa));
  if (length > 1e-8) {
    const double fraction = std::max(0.0, std::min(1.0, (station - start.s) / length));
    curvature_magnitude = std::abs(start.kappa + fraction * (end.kappa - start.kappa));
  }
  double limit = steady_speed_limit(curvature_magnitude);
  // Back-propagate each upcoming curve's speed using the configured deceleration.
  for (std::size_t i = segment + 1; i < path_ref.size(); ++i) {
    const double curve_speed = steady_speed_limit(path_ref[i].kappa);
    const double distance = std::max(0.0, path_ref[i].s - station);
    limit = std::min(limit,
      std::sqrt(curve_speed * curve_speed + 2.0 * UsingParams.max_deceleration * distance));
  }
  return limit;
}

void PathFollow::SteeringLinearAttenuation()
{
  const double gain = SteeringGain(cmd.angular.z);
  if(cmd.linear.x>UsingParams.turn_linear_limit)
    cmd.linear.x = RecordLimit(Limit::SteeringAttenuation, cmd.linear.x,
      UsingParams.turn_linear_limit+(cmd.linear.x-UsingParams.turn_linear_limit)*gain);
  steering_linear_ceiling_=UsingParams.turn_linear_limit+
    (UsingParams.Linear_max-UsingParams.turn_linear_limit)*gain;
}

void PathFollow::Stop()
{
  SetStopState(ControlState::Blocked,"invalid LQR reference or trajectory");
  path_flag=false;
}
